# Generac Evolution 2.0 (Air-Cooled) Protocol Specification

Reverse-engineered from genmon (`genmonlib`) for a clean-room Rust reimplementation.
Target: Generac Guardian 24 kW air-cooled, **Evolution 2.0** controller
(`controller = evolution2`, product-model register `0x0000 == 0x15`,
`Controller Detected: "Evolution 2.0, Air Cooled"`), serial `/dev/ttyGenerac`,
config defaults everywhere else.

Terminology used below:
- **Evo2** = Evolution 2.0 air-cooled (the target). Fork points from Evo1 / liquid-cooled / Nexus are called out but only the Evo2 air-cooled path is specified.
- Register addresses are the 16-bit Modbus data address "on the wire" (0-based), written as 4 hex chars matching genmon's dict keys.
- genmon stores every register response as a **hex string** (e.g. a 2-byte register → 4 hex chars, a 4-byte register → 8 hex chars). All decode formulas below operate on `int(hexstring, 16)`.

Source files: `modbusbase.py`, `mymodbus.py`, `modbus_evo2.py`, `myserial.py`, `generac_evolution.py`, `controller.py`, `mycrypto.py`.

---

## 1. Serial link

From `myserial.py::SerialDevice.__init__` and the evo2 construction chain
(`generac_evolution.py::SetupClass` → `ModbusEvo2(...)` with **no rate/parity args** →
`ModbusProtocol.__init__` → `SerialDevice`), plus `modbusbase.py::ModbusBase.__init__`.

| Parameter | Value (evo2, defaults) | Source |
|---|---|---|
| Baud rate | **9600** | `ModbusBase.__init__` reads `serial_rate` (default `9600`). `ModbusEvo2` passes `rate=9600` default but the config value wins via `self.Rate`. Evo1 uses the same 9600 — **evo2 does NOT change baud**. |
| Data bits | **8** (`serial.EIGHTBITS`) | `sevendatabits=False` default in `SerialDevice` |
| Parity | **None** (`PARITY_NONE`) | config `serial_parity` default `"None"` → `self.Parity=None`; `SerialDevice` sets `PARITY_NONE` |
| Stop bits | **1** (`STOPBITS_ONE`) | `OnePointFiveStopBits=None` → `STOPBITS_ONE` |
| Flow control | **none** | `xonxoff=False`, `rtscts=False` (RtsCts default False), `dsrdtr=False` |
| Exclusive open | yes (pyserial ≥3.3) | `serial.Serial(exclusive=True)` |

So the line is classic **9600 8N1, no flow control**.

### Timeouts / timing
- **Read timeout:** `SerialDevice.timeout = 0.05` s (50 ms). The read thread loops calling `read(in_waiting or 1)`; it blocks up to 50 ms when idle. There is no enforced RTU 3.5-char inter-frame gap on RX — genmon frames purely by parsing (address/function/length) and CRC.
- **Write timeout:** `writeTimeout = None` (block until sent).
- **Per-transaction timeout** `ModBusPacketTimoutMS` (`mymodbus.py::ModbusProtocol.__init__`):
  ```
  ModBusPacketTimoutMS = ((1/Rate)*10*10*2)*1000 + 3000  + AdditionalModbusTimeout*1000
  ```
  At 9600 baud, `AdditionalModbusTimeout=0` → **≈ 3020.8 ms** (`.00208 s` framing term + 3000 ms fixed). This is the wall-clock limit `ProcessOneTransaction` waits for a complete valid response before declaring `ComTimoutError` and flushing. (Not TCP here, so no +2000.)
- **Poll pacing:** `ProcessOneTransaction` sleeps `0.01 s` (or `0.03 s` if `optimizeforslowercpu`) between buffer polls while awaiting a response. Typical round-trip is ~30 ms, occasionally up to ~950 ms.
- **Inter-frame handling on TX:** none special. Before sending, `ProcessOneTransaction` checks for leftover RX bytes; if any exist it counts `UnexpectedData` and flushes ("Flushing, unexpected data. Likely timeout.").
- **Retry on error:** On a framing/CRC/address error (`GetPacketFromSlave` returns `False`), the transaction `sleep(1)`, flushes, and returns `""` (no automatic re-request within the same call). Re-reads happen on the next `MasterEmulation` pass. On timeout: flush + return `""`. The **serial number** register is explicitly re-requested if incomplete (`MasterEmulation`, `InitDevice`).

---

## 2. Wire protocol

### 2.0 Big picture / the Evo2 fork point
`ModbusEvo2` (in `modbus_evo2.py`) subclasses `ModbusProtocol` (`mymodbus.py`). **On the wire, an Evo2 register read/write is byte-for-byte identical to classic Modbus RTU.** The Evo2 class only *adds* behavior:
1. It may prepend an **encrypted "unlock" sequence** (Section 2.6) before a transaction — but **only after the controller has returned more than `MaxExceptions` (default 2) Modbus ACK exceptions** (`ModbusEvo2.Encapsulating()` returns `ExcepAck > MaxExceptions`, unless `evo2_bypass_encapsulation=true`). Under normal, healthy operation genmon sends **plain Modbus RTU** — the encapsulation is a recovery path.
2. It intercepts responses to the special encapsulation register `0xEA60` and does not treat them as normal register data (`ModbusEvo2.UpdateRegistersFromPacket`).

Everything in 2.1–2.5 is the plain RTU protocol shared with Evo1; it is what the Rust reader needs 99% of the time.

### 2.1 Addresses & function codes
- **Master (genmon) address / slave address:** `0x9D` (config `address`, default `"9d"`). The request's address byte is `0x9D`; the controller responds with the **same** address `0x9D`. `CheckResponseAddress` accepts a reply whose address equals `self.Address` (0x9D) or an optional `response_address` (unset by default).
- **Function codes** (`modbusbase.py`):
  | Code | Meaning | Used for |
  |---|---|---|
  | `0x03` | Read Holding Registers | **all register reads** (default) |
  | `0x04` | Read Input Registers | only if `use_modbus_fc4=true` (NOT default). If set, genmon *aliases* read-holding to 0x04. |
  | `0x01` | Read Coils | not used on evo2 |
  | `0x06` | Write Single Register | available, not used by evo2 command paths |
  | `0x10` | Write Multiple Registers | **all writes** (see Section 6) |
  | `0x0F` | Write Multiple Coils | not used on evo2 |
  | `0x14`/`0x15` | Read/Write File | not used on evo2 |

### 2.2 Read request frame (function 0x03) — `CreateMasterPacket`
Byte layout (all fixed-length, big-endian fields):
```
[0] 0x9D              slave address
[1] 0x03              function
[2] reg_hi            register address high byte
[3] reg_lo            register address low byte
[4] len_hi           number of 16-bit registers, high byte
[5] len_lo           number of 16-bit registers, low byte
[6] crc_lo           CRC-16 low byte   (see 2.5)
[7] crc_hi           CRC-16 high byte
```
Length is in **words (registers)**, not bytes. genmon's register dict stores *byte* lengths, and requests `bytes//2` words (`InitDevice`, `MasterEmulation`).

### 2.3 Read response frame
```
[0] 0x9D              address
[1] 0x03              function (must echo request)
[2] byte_count        = 2 * (words read)
[3 .. 3+byte_count-1] payload (big-endian, MSB-first per register)
[.. ] crc_lo
[.. ] crc_hi
```
Parsing (`GetPacketFromSlave`): read `byte_count` at offset 2, then wait until `byte_count + MBUS_RES_PAYLOAD_SIZE_MINUS_LENGTH` bytes are present, where `MBUS_RES_PAYLOAD_SIZE_MINUS_LENGTH = addr(1)+func(1)+len(1)+crc(2) = 5`. Then CRC-check.
The stored register hex string is bytes `[3 .. 3+byte_count)` concatenated as `%02x` (`_URFP`, loop `range(3, length+3)`).

### 2.4 Exception response frame
```
[0] 0x9D
[1] function | 0x80        (MBUS_ERROR_BIT = 0x80)
[2] exception_code
[3] crc_lo
[4] crc_hi
```
Detected when `buffer[1] & 0x80`. Minimum length `MIN_PACKET_ERR_LENGTH = 5`. CRC is still validated. Exception codes (`GetExceptionString`):
`0x01` Illegal Function, `0x02` Illegal Address, `0x03` Illegal Data Value, `0x04` Slave Device Failure, `0x05` **Acknowledge** (drives Evo2 encapsulation), `0x06` Busy, `0x07` NACK, `0x08` Memory Parity Error, `0x0A` Gateway Path Unavailable, `0x0B` Gateway Target Failed.
Each increments a per-type counter; **`0x05` increments `ExcepAck`**, which is what `ModbusEvo2.Encapsulating()` tests.

### 2.5 CRC
- Algorithm: **CRC-16/MODBUS** (`crcmod.predefined.mkCrcFun("modbus")`): polynomial `0x8005` (reflected `0xA001`), **init `0xFFFF`**, refin=true, refout=true, xorout `0x0000`.
- Computed over all bytes **except** the trailing 2 CRC bytes.
- **Byte order on the wire: low byte first, then high byte** (`Packet.append(crc & 0xFF); Packet.append(crc >> 8)`).
- Verify (`CheckCRC`): `expected = (last_byte << 8) | second_to_last_byte`; compare to CRC of `packet[:-2]`.

### 2.6 Evo2 encapsulation / unlock sequence (recovery path only)
Implemented in `modbus_evo2.py`. **Trigger:** `Encapsulating()` returns true when `ExcepAck > MaxExceptions` (default `MaxExceptions=2`) and `evo2_bypass_encapsulation` is false. When triggered, `ProcessTransaction`/`ProcessWriteTransaction` first call `SendUnlockSequence` (rate-limited: only re-sent if `ExcepAck` changed, or never sent, or `> evo2_unlock_interval` minutes (default 3) since last).

`SendUnlockSequence` issues **three Write-Multiple-Registers (0x10) writes to register `0xEA60`** (`ModbusEncapsulationRegister = "ea60"`), each carrying an obfuscated AES-encrypted copy of the original read request:

- **Crypto:** AES-128-CBC (`mycrypto.py`), 16-byte block. Fixed IV `C0 94 FB EB F5 96 43 7F A2 2E FA 84 FC C5 21 52`. 16 candidate keys are embedded; **key[0]** = `4A 2A A3 E4 7E E0 42 2C A4 BC 8D 1D 52 DE D9 69` is the one instantiated. `EncryptBuff` zero-pads to a multiple of 16.
- **NybbleSwap:** a per-16-byte-pair nibble-scramble applied to the 32-byte buffer (see `NybbleSwap`, even/odd index rules).
- Message 1 (`cmd 0xF1,0x01`): 16-byte plaintext header `sn = 00 00 00 05 06 02 04 04 01 E3 00…` (index-9 byte must be `0xE3`) + AES(request), nibble-swapped, prefixed `0xF1 0x01`.
- Message 2 (`cmd 0xF1,0x51`): AES(request) padded to 2×blocksize, nibble-swapped, prefixed `0xF1 0x51`.
- Message 3 (`cmd 0xF1,0xA7`): the `sn_plaintext` buffer prefixed `0xF1 0xA7`, written with **`min_response_override=6`** (its reply is shorter than a normal Modbus response).

Responses to `0xEA60` are recognized in `ModbusEvo2.UpdateRegistersFromPacket` and discarded (not stored as register data). The master→slave command-byte handshake observed: `F1 01 → F1 23`, `F1 51 → F1 65`, `F1 A7 → …`.

**Rust guidance:** Implement plain RTU first. The unlock path is only needed if the controller starts returning `0x05` ACK exceptions to normal reads. If you never see ACK exceptions, you can omit encapsulation (equivalent to `evo2_bypass_encapsulation=true`).

---

## 3. Register map (Evolution 2.0, AIR-COOLED)

genmon reads every key in `BaseRegisters` and `PrimeRegisters` (defined in `Evolution.__init__`). Lengths in the dict are **bytes**; the request asks `bytes/2` words. Decoders are the `Get*` methods in `generac_evolution.py` (helpers `GetParameter`/`GetParameterBit` in `controller.py`).

### 3.1 Polling cadence
- **`InitDevice`** (once at startup): serial number (`01F4`, 5 words), alarm log head, start log head, service log head, then **all** `PrimeRegisters`, then **all** `BaseRegisters`, then model detection.
- **`MasterEmulation`** (main loop, repeated): iterates all `BaseRegisters` in order; **before every 6th base register** it re-polls the entire `PrimeRegisters` set (`counter % 6 == 0`). So prime registers (alarm/status `0001`, utility volts `0009`, last alarm `05f1`, etc.) are refreshed ~6× more often than base registers. Serial number re-requested if missing.
- **Log registers** (`UpdateLogRegistersAsMaster`): only re-read when alarm/status register `0001` changes value (`CheckForAlarms`).
- `002a` firmware/hardware and `0000`/`0019` model are effectively static; polled as normal base registers but values don't change.

### 3.2 Core telemetry registers (Evo2 air-cooled path)

| Reg | Words×2=bytes | Name | Decode (evo2 AC) | Units | Function |
|---|---|---|---|---|---|
| `0000` | 2 | Product model / controller type | `int(v,16)`; `0x15`=Evo2 AC | — | `DetectController`, `GetController` |
| `0001` | **4** | Alarm & engine/switch status | 32-bit; see 3.3 | bitfield | `GetEngineState`,`GetSwitchState`,`GetAlarmState`,`ServiceIsDue` (PrimeRegister) |
| `0005` | 2 | Exercise time-of-day | hi=hour, lo=min (BCD-free, plain hex bytes) | h:m | `GetExerciseTime` |
| `0006` | 2 | Exercise day / quiet flag | hi=day-of-week (Sun=0…), lo=quiet (00/01) | — | `GetExerciseTime` |
| `0007` | 2 | Engine RPM | `int(v,16)` | RPM | `GetRPM` |
| `0008` | 2 | Frequency | **Evo AC: `int(v,16)` (Divisor=1.0)** → e.g. `60` = 60.0 Hz. (LC/Synergy divide by 10 — NOT evo2) | Hz | `GetFrequency` |
| `0009` | 2 | Utility (line) voltage | `int(v,16)`; single-phase → no divider | V | `GetUtilityVoltage` (PrimeRegister) |
| `000a` | 2 | Battery voltage | `int(v,16)/10.0` | V | `GetBatteryVoltage` |
| `000b` | **4** | Engine run-time hours | `int(v,16)` (+`additionalrunhours` if set) | h | `GetRunHours` (AC path) |
| `000d` | 2 | Update/status bits | D0=powered-up, D1=time changed, D2=exercise changed (cleared on read) | bits | `CheckResetableBits` (PrimeRegister) |
| `000e` | 2 | Gen time HH:MM | hi=hour, lo=min | — | `GetDateTime` |
| `000f` | 2 | Gen date MM:DD | hi=month, lo=day | — | `GetDateTime` |
| `0010` | 2 | Gen day-of-week / year | hi=DOW(Sun=0), lo=year-2000 | — | `GetDateTime` |
| `0011` | 2 | Utility threshold (dropout) voltage | `int(v,16)` | V | `GetThresholdVoltage` |
| `0012` | 2 | Generator output voltage | `int(v,16)` | V | `GetVoltageOutput` |
| `0018` | 2 | Failed-to-exercise bit | D0, cleared on read | bit | `CheckResetableBits` (PrimeRegister) |
| `0019` | 2 | Model ID | `int(v,16)` → `ModelLookUp_EvoAC2` (24kW = ID **21**) | — | `GetModelInfo` |
| `001a` | 2 | Hours until Service A | `int(v,16)` | hrs | `GetServiceDue("A")` |
| `001b` | 2 | Service A due date | `int(v,16)*86400` (Evo2: no +1 day) → epoch | date | `GetServiceDueDate("A")` |
| `001e` | 2 | Hours until Service B | `int(v,16)` | hrs | `GetServiceDue("B")` |
| `001f` | 2 | Service B due date | `int(v,16)*86400` epoch | date | `GetServiceDueDate("B")` |
| `0022` | 2 | Battery check due date | `int(v,16)*86400` epoch | date | `GetServiceDueDate("BATTERY")` (EvoAC lookup) |
| `002a` | 2 | HW (hi) + FW (lo) version | HW `= (v>>8)/100` → `V%.2f`; FW `= (v&0xFF)/100` → `V%.2f` | — | `GetHardwareVersion`,`GetFirmwareVersion` |
| `002b` | 2 | Startup delay (Evo AC) | `int(v,16)` | s | `GetStartupDelay` |
| `002c` | 2 | Exercise time HH:MM (Evo write target) | hi=hour, lo=min | — | write only |
| `002d` | 2 | Exercise frequency (Evo2 enhanced) | lo byte: 00=weekly,01=biweekly,02=monthly | — | `GetExerciseTime` (enhanced) |
| `002e` | 2 | Exercise day (Evo write) / day-of-month (monthly) | lo=day | — | `GetExerciseTime` monthly |
| `002f` | 2 | Quiet mode | lo=00/01 | — | write (SetGeneratorQuietMode) |
| `0051` | 2 | Bootcode version | raw | — | base poll |
| `0054` | 2 | Hours since activation (protection) | `int(v,16)` (Evo2 & LC) | h | `GetTimeSinceActivation` |
| `0062` | 2 | LED / generator state (Evo2, PowerPact) | see 3.4 | — | `GetLedState` |
| `05ed` | 2 | Ambient temperature sensor (Evo2/LC) | `int(v,16)` (°F as-is; metric → `ConvertFahrenheitToCelsius`) | °F | `DisplayMaintenance` |
| `05ee` | 2 | Battery charger current (CT) | `int(v,16)` = mA; `/1000.0` for A | mA | `DisplayStatus` "Battery Charger Current", `GetBatteryStatusAlternate` |
| `05f1` | 2 | Last alarm code | `int(v,16)` → `GetAlarmInfo` | — | `GetAlarmState` fallback (PrimeRegister) |
| `05f4` | 2 | Output current CT1 (L1) | raw counts, see 3.5 | — | `GetCurrentOutput("ct1")` |
| `05f5` | 2 | Output current CT2 (L2) | raw counts, see 3.5 | — | `GetCurrentOutput("ct2")` |
| `05f6` | 2 | Current calibration 1 | `int(v,16)` (display only) | — | `DisplayMaintenance` |
| `05f7` | 2 | Current calibration 2 | `int(v,16)` (display only) | — | `DisplayMaintenance` |
| `023b` | 2 | Utility **pickup** voltage (Evo2 & LC) | `int(v,16)` | V | `GetPickUpVoltage` |
| `0208` | 2 | Calibrate volts | `int(v,16)` (display) | — | `DisplayMaintenance` |
| `003a` | **4** | CT sensor (legacy power path) | used only if `legacy_power=true` | — | `GetCurrentOutput` legacy |
| `003c` | 2 | Raw RPM sensor (RPM×10 on AC) | raw | — | experimental |
| `01f4` | **10** | Serial number (5 words) | see Section 4 | ASCII | `GetSerialNumber` |

Other `BaseRegisters` keys (`0033`,`0034`,`0035`,`0036`,`0037`,`0038`,`0039`,`0032`,`0055`,`0056`,`0057`,`0058`,`0059`,`005a`,`005c`,`005d`,`005e`,`0062`,`05fa`,`05f2`,`05f3`,`0212`,`0213`,`004c`,`020a`–`025a`, etc.) are polled but are either liquid-cooled-only, Nexus-only, or unknown/experimental for Evo2 AC. They are read and cached but not decoded into user-facing values on the Evo2 AC path. The Rust reader may poll them for completeness or skip them; nothing in the Evo2 AC decode depends on them except where listed above. `0213` = WiFi RSSI (Evo2) if desired.

### 3.3 Register `0001` decode (32-bit alarm+state) — the most important register
Stored as 8 hex chars. `RegVal = int(v,16)`, then filtered: `FilterReg0001(RegVal)` — if `ignore_unknown=true` (default) and `Reg0001IsValid` fails or value is in an ignore list, the **previous** value is kept. `Reg0001IsValid(rv) = (rv & 0xFFF0FFC0) == 0`.

**Switch state** (`GetSwitchState`, masks on low 16 bits unless noted):
| Test | State |
|---|---|
| `rv & 0xFFFF == 0x0000` | Auto |
| `rv & 0xFFFF == 0x0007` | Off |
| `rv & 0x000F0000 == 0x000F0000` | Off via Remote Command (Evo4.5L) |
| `rv & 0xFFFF == 0x0006` | Manual |
| `rv & 0xFFFF == 0x0017` | Two Wire Stop (momentary) |
| else | System in Alarm |

**Engine state** (`GetEngineState`, mask `0x001F0000`, i.e. bits 16–20 = engine state nibble):
| `rv & 0x001F0000` | State |
|---|---|
| `0x00010000` | Startup Delay Timer Activated (records timestamp) |
| `0x00020000` | Cranking (or "Cranking in Alarm" if `SystemInAlarm`) |
| `0x00030000` | Running (or "Running in Alarm") |
| `0x00040000` | Exercising |
| `0x00050000` | Cooling Down |
| `0x00060000` | Running in Warning |
| `0x00080000` | Stopped in Alarm |
| `0x00090000` | Stopped |
| `0x000A0000` | Stopped in Warning |
| `0x000B0000` | Cranking Paused |
| `0x000D0000` | Cranking in Warning |
| `0x000E0000` | Cranking in Alarm |
| `0x000F0000` | Off - Remote Switch Off (Evo4.5L) |
| `0x00000000` | Off - Ready |
| `0x001F0000` | Firmware Update in Progress (Evo4.5L) |
| else | UNKNOWN |

**Alarm state** (`GetAlarmState`): only meaningful when `GetSwitchState()` contains "alarm". Then `AlarmValues.get(RegVal & 0x0FFFF, ...)` maps the **low 16 bits** to a string. Full Evo2-relevant table (`AlarmValues`, from `GetAlarmState`):

`0x01` Low Battery · `0x02` High Temperature · `0x03` Controller Fault · `0x05` Low Fuel Pressure · `0x08` Low Coolant · `0x0A` Low Oil Pressure · `0x0B` Overcrank · `0x0C` Overspeed · `0x0D` RPM Sense Loss · `0x0F` Change Oil & Filter · `0x10` Inspect Air Filter · `0x11` Change Air Filter · `0x12` Check Spark Plugs · `0x13` Change Spark Plugs · `0x14` Check Battery · `0x15` Underspeed · `0x16` Change Coolant · `0x18` Wiring Error · `0x19` Check Engine · `0x1A` Missing Cam Pulse · `0x1B` Missing Crank Pulse · `0x1C` Throttle Failure · `0x1D` Over Voltage · `0x1E` Under Voltage · `0x1F` Service A Due · `0x20` Service B Due · `0x22` CANbus Error · `0x23` Ignition Fault · `0x24` Overload · `0x27` Firmware Error-25 · `0x28` Fuse Problem · `0x29` Battery Problem · `0x2A` Charger Warning · `0x2B` Charger Missing AC · `0x2D` Overload Cooldown · `0x30` Ruptured Tank · `0x31` Low Fuel Level · `0x32` Low Fuel Pressure · `0x34` Emergency Stop · `0x38` Very Low Battery · `0x46`–`0x50` Evo4.5L engine faults · `0x72` No Rotation Warning (Evo2 validated).
If unknown, falls back to reading `05f1` last-error-code → `GetAlarmInfo` (ALARMS.txt lookup).

**Service due** (`ServiceIsDue`): `BitIsEqual(rv, 0xFFF0FFFF, 0x0000001F)` → Service A due; `... == 0x00000020` → Service B due. Else compares hour counters `001a`/`001e` ≤ 1.

### 3.4 Register `0062` LED / "Generator State" (`GetLedState`, Evo2 & PowerPact)
`vi = int(v,16)`. `new_flag = (vi & 0x0100) != 0` (high byte 1 = fresh value). `letter = chr(vi & 0x00FF)`:
`'G'`→"Ready to Run", `'Y'`→"Not Running with Alarms or Warnings Active", `'R'`→"Switch Off or Alarms Active", `'U'`→"Running, no Alarms", `'N'`→"Running with Warnings", else Unknown.

### 3.5 Output current (Evo2 air-cooled) — `GetCurrentOutput`
Fork point: Evo2 AC takes the `EvolutionController and not LiquidCooled` branch, and (default `legacy_power=false`) the **non-legacy** sub-branch.

Preconditions: returns `0` unless `PowerMeterIsSupported()` (true for Evo2 AC with known kW) **and** engine state is not "Stopped"/"Off"/empty. External-CT data is checked first (`UseExternalCTData`, default false → skipped).

Raw read (non-legacy):
```
ct1 = int(reg 05f4, 16)          # L1 counts
ct2 = int(reg 05f5, 16)          # L2 counts
leg == "ct1": current_raw = ct1
leg == "ct2": current_raw = ct2
leg == None : current_raw = ct1 + ct2      # total
current_raw = abs(signed32(current_raw))    # signed32(x) = -(x & 0x80000000) | (x & 0x7FFFFFFF)
```
Divisor (config `currentdivider` unset, `ModelLookUp_EvoAC` entry for ID 21 = `None`, non-legacy):
```
leg == None : Divisor = 20.0     # (CT1+CT2)/2 average, and CT is already ÷10  → ÷20 total
leg != None : Divisor = 10.0     # single leg, CT ÷10
CurrentOffset = config currentoffset or 0.0
CurrentOutput = round((current_raw + CurrentOffset) / Divisor, 2)
```
**Out-of-bounds clamp:** only if output voltage `0012` > 100 V. If `CurrentOutput > NominalKW*1000/NominalLineVolts + 2` → clamp to `NominalKW*1000/NominalLineVolts`; if `< 0` → 0. (For 24 kW @ 240 V nominal, max ≈ 100 A, so real readings pass through.)

Per-leg values shown as "Current L1"/"Current L2"; total shown as "Output Current".

### 3.6 Output power — `GetPowerOutput`
No dedicated power register on Evo2 AC. Computed:
```
if engine running:
  Current = GetCurrentOutput(total, float)     # amps, Section 3.5
  Voltage = GetVoltageOutput(int)              # reg 0012
  PowerOut_W = Voltage * Current               # power factor assumed 1.0
  kW = round(PowerOut_W / 1000.0, 3)
```
(External CT "power" is checked first but disabled by default.)

### 3.7 Frequency, RPM, voltages recap (Evo2 AC)
- **RPM** = `int(reg 0007, 16)`.
- **Frequency** = `int(reg 0008, 16)` as-is, formatted `%2.1f Hz` (Evo AC uses Divisor 1.0 — do **not** divide by 10; that is the LC/Synergy path).
- **Output voltage** = `int(reg 0012, 16)` V.
- **Utility voltage** = `int(reg 0009, 16)` V (single-phase: no divider; 3-phase AC would ÷2).
- **Threshold voltage** = `int(reg 0011, 16)` V. **Pickup voltage** = `int(reg 023b, 16)` V (Evo2 path; Evo1 AC would return default 190).
- **Battery voltage** = `int(reg 000a, 16)/10` V.
- **Battery charger current** = `int(reg 05ee, 16)` mA.
- **Ambient temp** = `int(reg 05ed, 16)` °F.

### 3.8 Run hours / activation / service (Evo2 AC)
- **Total Run Hours** = `int(reg 000b, 16)` (32-bit reg; whole hours), formatted `%.2f`. Plus `additionalrunhours` config if set.
- **Time Since Activation** = `int(reg 0054, 16)` hours (Evo2 & LC only).
- **Service A/B hours-remaining** = `int(001a/001e,16)`; **due dates** = `int(001b/001f,16) * 86400` seconds → local date (Evo2 does **not** add the extra 86400 that Evo1 adds).

---

## 4. String / blob registers

### 4.1 Serial number — reg `0x01F4`, length 5 words (10 bytes / 20 hex chars)
`SERIAL_NUM_REG = 0x01F4`, `SERIAL_NUM_REG_LENGTH = 5`. `GetSerialNumber`:
- If the register hex string starts with `"ff"` (`Value[0]=='f' and Value[1]=='f'`) → controller replaced → "None…".
- Otherwise decode with `HexStringToString`: interpret the 10 register bytes as **ASCII**, stop at the first `0x00`. Generac stores each serial digit as its ASCII byte, so the 10 bytes are ASCII `'0'..'9'`.
  - Example from source comment: bytes `30 30 30 37 37 32 32 39 38 37` → `"0007722987"`.
  - For our unit (serial `3008505476`): bytes `33 30 30 38 35 30 35 34 37 36`, hex string `"33303038353035343736"` → `"3008505476"`.
- Validation (`ValidateRegister`): serial register value must be exactly 20 hex chars.

### 4.2 Log pages (start/stop, alarm, service) — read only on alarm change
Each is a block of consecutive registers, `LOG_DEPTH = 50` entries:
| Log | Start reg | Stride (words) | Entry length |
|---|---|---|---|
| Start/Stop | `0x012C` | 4 | 16 hex chars (8 bytes) |
| Alarm (Evo) | `0x03E8` | 5 | 20 hex chars (10 bytes) |
| Service (Evo) | `0x04E2` | 4 | 16 hex chars |

Entry byte layout (`ParseLogEntry`, non-PreNexus, hex-char offsets into the stored string):
```
[0:2]   Log code (→ decoder table)
[2:4]   entry number (increments per new entry)
[4:6]   minutes      [6:8] hours
[8:10]  month        [10:12] seconds
[12:14] year         [14:16] day
[16:20] alarm code (alarm log only, 20-char entries)
```
An all-zero / month-0 or month>12 entry = empty slot (normal end of log).

**Log-code decoder tables** (Evo2 AC uses `StartLogDecoder` for start log, and `AlarmLogDecoder_EvoAC` for both alarm and service logs):

`StartLogDecoder`: `0x28` Switched Off, `0x29` Running-Manual, `0x2A` Stopped-Auto, `0x2B` Running-Utility Loss, `0x2C` Running-2 Wire Start, `0x2D` Running-Remote Start, `0x2E` Running-Exercise, `0x2F` Stopped-Alarm.

`AlarmLogDecoder_EvoAC` (key excerpts): `0x08` WIRING ERROR, `0x13` FIRMWARE ERROR-25, `0x14` Low Battery, `0x15` Exercise Set Error, `0x16` Service Schedule B, `0x17` Service Schedule A, `0x18` Inspect Battery, `0x19` SEEPROM ABUSE, `0x1C` Stopping, `0x1D` FIRMWARE ERROR-9, `0x1E` Fuel Pressure, `0x1F` Battery Problem, `0x20` Charger Warning, `0x21` Charger Missing AC, `0x22` Overload Warning, `0x23` Overload Cooldown, `0x25` VSCF Warning, `0x26` USB Warning, `0x27` Download Failure, `0x28` High Engine Temp, `0x29` Low Oil Pressure, `0x2A` Overcrank, `0x2B` Overspeed, `0x2C` RPM Sense Loss, `0x2D` Underspeed, `0x2E` Controller Fault, `0x2F` FIRMWARE ERROR-7, `0x30` WIRING ERROR, `0x31` Over Voltage, `0x32` Under Voltage, `0x33` Overload Remove Load (**on Evo2 FW ≥ 1.14 this is remapped to "No Rotation Warning"**), `0x34` Low Volts Remove Load, `0x35` Stepper Over Current, `0x36` Fuse Problem, `0x39` Loss of Speed Signal, `0x3A` Loss of Serial Link, `0x3B` VSCF Alarm, `0x3C` Schedule B Serviced, `0x3D` Schedule A Serviced, `0x3E` Battery Maintained, `0x3F` Maintenance Reset, `0x78` No Wi-Fi Module (Evo2 validated).
For alarm-log entries whose code is unknown, genmon also reads the trailing 4-hex alarm code `[16:20]` and looks it up in `data/ALARMS.txt` (`GetAlarmInfo`, `!`-delimited: `code!?!name!desc!info`).

### 4.3 ALARMS.txt lookup (external data file)
`GetAlarmInfo(errorcode_hex)`: opens `data/ALARMS.txt`, matches `int(errorcode,16)` against field 0, returns field 2 as the name. Error code `"0000"` = no alarm since power cycle. This is a data-file dependency, not a register.

---

## 5. Validation values (generator RUNNING now)

Reproduce each reported value from the register(s) and decode. Register values below are the expected **hex strings** genmon caches.

| Reported | Register(s) | Decode | Expected raw |
|---|---|---|---|
| Battery 13.7 V | `000a` | `int/10` | `0x0089` (137) |
| Charger ≈1500 mA | `05ee` | `int` (mA) | `0x05DC` (1500) |
| RPM ≈3600 | `0007` | `int` | `0x0E10` (3600) |
| Freq 60.00 Hz | `0008` | `int` (Divisor 1.0) → `%2.1f` | `0x003C` (60) |
| Output 238 V | `0012` | `int` | `0x00EE` (238) |
| Output current total ~14–19 A | `05f4`+`05f5` | `abs(signed32(ct1+ct2))/20.0` | e.g. ct1≈`0x0190`(400)+ct2≈`0x00C8`(200)=600 → 600/20 = 30? — see note |
| L1 ~19–20 A | `05f4` | `int/10.0` | ct1 ≈ `0x00C4`(196)→19.6 A |
| L2 ~9–18 A | `05f5` | `int/10.0` | ct2 ≈ `0x005A`(90)→9.0 A … `0x00B4`(180)→18.0 |
| Power ~3.4–4.6 kW | computed | `Voltage(0012) * Current_total / 1000` | 238 × ~17 A ≈ 4.05 kW |
| Utility 0 V (outage) | `0009` | `int` | `0x0000` |
| Threshold 156 V | `0011` | `int` | `0x009C` (156) |
| Pickup 190 V | `023b` | `int` (Evo2) | `0x00BE` (190) |
| Ambient 62–63 °F | `05ed` | `int` (°F) | `0x003E`(62)/`0x003F`(63) |
| Total Run Hours 182.0 | `000b` (32-bit) | `int` → `%.2f` | `0x000000B6` (182) |
| Time Since Activation 42905 h | `0054` | `int` | `0xA799` (42905) |
| Firmware V1.18 | `002a` low byte | `(v & 0xFF)/100` → `V%.2f` | low byte `0x76` (118) |
| Hardware V1.01 | `002a` high byte | `(v >> 8)/100` → `V%.2f` | high byte `0x65` (101) → full reg `0x6576` |
| Serial 3008505476 | `01f4` (5 words) | ASCII via `HexStringToString` | `"33303038353035343736"` |

**Note on current:** per-leg uses ÷10, total uses ÷20 (because total = (CT1+CT2), and the divisor folds in both the ÷10 CT scale and a ÷2 average). Given the reported L1≈19–20 A and L2≈9–18 A, the raw counts are `05f4 ≈ 190–200`, `05f5 ≈ 90–180`; total = `(190+180)/20 ≈ 18.5 A` region, consistent with "Output current ~14–19A total." Power then = 238 V × ~17 A ≈ 4.0 kW, within the 3.4–4.6 kW band as current fluctuates. All decodes reproduce the reported values.

Sanity checks for controller identity: `0000 == 0x0015` (Evo2 AC), `0019 == 0x0015` (21 = 24 kW model in `ModelLookUp_EvoAC2`), giving Nominal 24 kW / 60 Hz / 3600 RPM / 240 V.

---

## 6. Write path / controller commands (Evolution 2.0)

### 6.1 Write function code and frame — `CreateMasterPacket` (function 0x10)
All genmon commands on Evo2 use **Write Multiple Registers (0x10)** via `ProcessWriteTransaction(Register, Length_words, Data_bytes)` → `_PWT` (`IsSingle=False`, `IsCoil=False` → cmd `0x10`). Single-register write (0x06) and coil writes exist in the base class but **are not used** by any Evo2 command path.

Request frame:
```
[0] 0x9D                 address
[1] 0x10                 function (write multiple registers)
[2] reg_hi               starting register address high
[3] reg_lo               starting register address low
[4] num_regs_hi          number of 16-bit registers, high
[5] num_regs_lo          number of 16-bit registers, low
[6] byte_count           = 2 * num_regs  (= len(Data))
[7..] data bytes         big-endian, MSB first per register
[..] crc_lo, crc_hi
```
`Data` is a Python list of raw bytes; `Length` passed is `len(Data)//2` (word count). `CreateMasterPacket` validates `len(data)/2 == length` and `len(data) != 0`.

Expected write response (`GetPacketFromSlave`, `MIN_PACKET_MIN_WRITE_RESPONSE_LENGTH = 8`):
```
[0] 0x9D  [1] 0x10  [2] reg_hi  [3] reg_lo  [4] num_regs_hi  [5] num_regs_lo  [6] crc_lo  [7] crc_hi
```

**Evo2 wrapper:** `ModbusEvo2.ProcessWriteTransaction` first calls `SendUnlockSequence` **iff** `Encapsulating()` (i.e. after >2 ACK exceptions), then `_PWT`. Under normal conditions writes go out as plain RTU 0x10.

### 6.2 Success verification
`_URFP` (via `ProcessWriteTransaction`→`ProcessOneTransaction`→`UpdateRegistersFromPacket`) validates the write response:
- Address must match (master `0x9D`, slave accepted by `CheckResponseAddress`).
- Slave function must equal master function (`0x10`).
- For `0x10`, the **register echoed in the response must equal the register written** (`SlaveRegister != Register` → "Error"). No value read-back beyond that; genmon does not re-read to confirm the effect. Write is `skipupdate=True` (cached register list is not updated from a write).

There is **no explicit ACK/arming beyond the echo check**. If the CRC or echo fails, the transaction returns `""` and the command is simply considered failed (retried on next user action).

### 6.3 Indexed-register command mechanism — `WriteIndexedRegister(register, value=None)`
Most control commands are issued through an **indexed-register** protocol (two sequential 0x10 writes), NOT by writing the target register directly:
1. **If `value` is provided:** write the 16-bit value to **register `0x0004`** (the "index value" register): `Data = [value_hi, value_lo]`, `ProcessWriteTransaction("0004", 1, Data)`.
2. Always: write the **command/index number** to **register `0x0003`** (the "index register"): `Data = [register_hi, register_lo]`, `ProcessWriteTransaction("0003", 1, Data)`.

So remote actions are "write the command code to index register 0003" (optionally preceded by "load a parameter into 0004"). Order matters: **0004 first, then 0003** (writing 0003 triggers the action). All within `ModBus.CommAccessLock`.

### 6.4 Remote start/stop/transfer/exercise — `SetGeneratorRemoteCommand`
Calls `WriteIndexedRegister(Register, value=None)` (no value stage; only writes command code to `0003`). Command → index code written to reg `0003`:

| Command string | Index code → reg 0003 | Effect |
|---|---|---|
| `setremote=stop` | `0x0000` | Remote stop (radio stop) |
| `setremote=start` | `0x0001` | Remote start (radio start), no transfer |
| `setremote=starttransfer` | `0x0002` | Start, then engage transfer switch |
| `setremote=startexercise` | `0x0003` | Start in quiet/exercise mode |
| `setremote=resetalarm` | `0x000D` | Reset alarm (works on Evo LC & **Evo2**, tested FW ≥ V1.15) |
| `setremote=auto` | `0x000F` | Set front-panel to Auto |
| `setremote=manual` | `0x000E` | Set front-panel to Manual |
| `setremote=off` | `0x0010` | Set front-panel to Off |
| `setremote=resetmaintalarm` | `0x0008` | (Reset maintenance alarm — see bug note) |
| `setremote=resetmainttimer` | `0x0009` | (Reset all maintenance timers — see bug note) |

**Bug note (copy behavior faithfully or fix):** in the Python, the `resetmainttimer`/`resetmaintalarm` branches use `Register == 0x0009` / `Register == 0x0008` (comparison, not assignment), so `Register` stays `0`, and the code then writes index `0x0000` (= stop). For a correct Rust implementation, intended codes are `0x0009` (reset maint timers) and `0x0008` (reset maint alarm) — but genmon as written mis-sends these. `resetalarm` (0x000D) is the reliable Evo2 reset.

**`TestCommand`** (`testcommand=<n>`, n=0..16) writes the raw index code `n` to reg `0003` with `value=0x000` — a diagnostic passthrough to the same index mechanism.

### 6.5 Quiet mode — `SetGeneratorQuietMode` (Evo2 supported)
Guard: allowed on Evo2 (and liquid-cooled) only. `setquiet=on/off`. Writes **directly** to register `0x002F` (not indexed):
```
Data = [0x00, ModeValue]     ModeValue: on=0x01, off=0x00
ProcessWriteTransaction("002f", 1, Data)
```

### 6.6 Set exercise time — `SetGeneratorExerciseTime`
On Evo2, `bEnhancedExerciseFrequency` is forced true (`DetectController`: Evo2/PowerPact/Synergy → enhanced). `bUseLegacyWrite` defaults false and the Evo1<V1.10 legacy check is skipped for Evo2 (`not self.Evolution2`). So Evo2 uses the **modern multi-register write** path (`SetGeneratorExerciseTime`, NOT `AltSetGeneratorExerciseTime`).

Command `setexercise=Day,HH:MM[,weekly|biweekly|monthly]`. Day-of-week map (modern): Sunday=0 … Saturday=6. Three direct writes, all under `CommAccessLock`, each `0x10`:
1. **Frequency** (enhanced only) → reg `0x002D`: `Data=[0x00, freq]` where weekly=0x00, biweekly=0x01, monthly=0x02.
2. **Day** → reg `0x002E`: `Data=[0x00, Day]` (day-of-week 0–6, or day-of-month for monthly).
3. **Time** → reg `0x002C`: `Data=[Hour, Minute]`.

Validation: minute 0–59, hour 0–23; weekly/biweekly day 0–6, monthly day 0–28. Biweekly/monthly rejected unless `bEnhancedExerciseFrequency` (true on Evo2).

**Legacy alternative** (`AltSetGeneratorExerciseTime`, only if `uselegacysetexercise=true` — not default for Evo2): computes seconds-from-now to the target, `WriteValue = seconds/128`, and `WriteIndexedRegister(0x0006, WriteValue)` (indexed write: value→0004, then 0x0006→0003). Documented for completeness; not the Evo2 default.

### 6.7 Set generator time/date — `SetGeneratorTimeDate`
Waits until system clock seconds == 0, then a **single** 0x10 write of **3 registers** starting at `0x000E` (regs 000E,000F,0010), 6 data bytes:
```
Data = [ d.hour, d.minute,        # 000e  (hour, minute)
         d.month, d.day,          # 000f  (month, day)
         0x00,   d.year-2000 ]    # 0010  (day-of-week always 0 when setting, year-2000)
ProcessWriteTransaction("000e", 3, Data)
```

### 6.8 Alarm acknowledge / reset / maintenance reset — capability flags
From `GetStartInfo`: for Evo2 (`Evo2 = EvolutionController and Evolution2`):
- `ResetAlarms = True` (Evo2 or EvoLC) → exposes `setremote=resetalarm` (index `0x000D`, §6.4).
- `AckAlarms = False` — no separate "acknowledge" command on Evo2.
- Maintenance reset: only via the (buggy) `resetmainttimer`/`resetmaintalarm` index codes above; not surfaced as a first-class button.
- `WriteQuietMode = EvoLC` — note the GUI flag gates quiet-mode on LC, but `SetGeneratorQuietMode` itself does allow Evo2 (§6.5).
- `RemoteButtons` (On/Off/Auto) = `RemoteButtonsSupported()` = **False for Evo2 AC** (only EvoLC returns true). However the underlying `setremote=auto/manual/off` index writes still exist and function; the GUI just may not present buttons.

### 6.9 Safety-relevant quirks
- **Write-triggering register is `0x0003`** — writing it initiates the action immediately; always stage the parameter into `0x0004` (or `0x002E`/`0x002C`) *before* writing `0x0003` (§6.3).
- genmon serializes all comms through `CommAccessLock`; multi-register command sequences (exercise time = up to 3 writes) must be atomic w.r.t. other polling to avoid interleaving. Replicate the lock/serialization in Rust.
- No genmon code blocks writes during cranking, but note engine-state (`0001`, §3.3) exposes Cranking states — a prudent Rust implementation should avoid issuing start/stop/transfer commands mid-crank; genmon relies on the controller to arbitrate.
- Remote commands are "fire and forget": success = the `0x10` echo matched (§6.2). To confirm an actual state change, re-read `0001` (engine/switch state) and/or `0062` (LED state) on the next poll.
- The `resetmainttimer`/`resetmaintalarm` bug (§6.4) means those two commands as-written send a **stop** (index 0). Do not port the `==` typo; use `0x0009`/`0x0008` intentionally if you implement them, and test carefully.

---

## Appendix A — Constants quick reference
- Slave/master address: `0x9D`
- Read fn: `0x03`; Write fn: `0x10`
- CRC: CRC-16/MODBUS, init `0xFFFF`, poly `0xA001` (reflected), **low byte first** on wire
- Serial: 9600 8N1, no flow control
- Per-transaction timeout: ≈3021 ms @ 9600 baud
- Encapsulation register: `0xEA60`; trigger: `ExcepAck > 2`; unlock cmds `0xF1 0x01 / 0x51 / 0xA7`
- Log depth: 50 entries; start `0x012C`/stride4, alarm `0x03E8`/stride5, service `0x04E2`/stride4
- Serial number: `0x01F4`, 5 words, ASCII
- Model detect: reg `0x0000 == 0x15` = Evo2 AC; model ID reg `0x0019 == 21` = 24 kW
