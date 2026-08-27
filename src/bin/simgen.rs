//! simgen: a simulated Generac Evolution 2.0 behind a pty.
//!
//! Prints the pty path, then answers Modbus like the real controller.
//! Point wattsupdog's `device` at that path to run the whole daemon against a
//! generator that isn't there:
//!
//! ```text
//! $ simgen            # or: simgen --idle
//! simgen: controller at /dev/pts/5
//! ```

use anyhow::Context;
use nix::sys::termios::{SetArg, cfmakeraw, tcgetattr, tcsetattr};
use std::io::{Read, Write};
use std::os::fd::AsFd;
use wattsupdog::sim::{SimulatedGenerac, request_frame_len};

fn main() -> anyhow::Result<()> {
    let idle = std::env::args().any(|a| a == "--idle");
    let mut sim = if idle {
        SimulatedGenerac::idle()
    } else {
        SimulatedGenerac::live_outage()
    };

    let pty = nix::pty::openpty(None, None).context("openpty")?;
    // Raw line discipline, or the pty will echo request bytes back at us.
    for fd in [pty.master.as_fd(), pty.slave.as_fd()] {
        let mut termios = tcgetattr(fd).context("tcgetattr")?;
        cfmakeraw(&mut termios);
        tcsetattr(fd, SetArg::TCSANOW, &termios).context("tcsetattr")?;
    }
    let path = std::fs::read_link(format!(
        "/proc/self/fd/{}",
        std::os::fd::AsRawFd::as_raw_fd(&pty.slave)
    ))
    .context("resolving pty path")?;
    println!("simgen: controller at {}", path.display());

    // Keep the slave open so the pty survives wattsupdog reconnects.
    let _slave_keepalive = pty.slave;
    let mut master = std::fs::File::from(pty.master);

    let mut pending: Vec<u8> = Vec::new();
    let mut chunk = [0u8; 256];
    loop {
        let n = master.read(&mut chunk).context("pty read")?;
        if n == 0 {
            continue;
        }
        pending.extend_from_slice(&chunk[..n]);
        while let Some(len) = request_frame_len(&pending) {
            if pending.len() < len {
                break;
            }
            let request: Vec<u8> = pending.drain(..len).collect();
            let response = sim.handle_request(&request);
            if !response.is_empty() {
                master.write_all(&response).context("pty write")?;
            }
        }
    }
}
