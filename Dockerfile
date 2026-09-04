# Static musl build -> scratch. All deps are pure Rust (serialport is built
# without libudev), so the only thing in the image is the binary.
FROM rust:alpine AS build
RUN apk add --no-cache musl-dev
WORKDIR /src
COPY . .
RUN cargo build --release --locked

FROM scratch
COPY --from=build /src/target/release/wattsupdog /wattsupdog
EXPOSE 9127
ENTRYPOINT ["/wattsupdog", "/etc/wattsupdog/config.toml"]
