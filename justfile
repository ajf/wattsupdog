build:
    cargo build

release:
    cargo build --release

test:
    cargo test

clippy:
    cargo clippy --all-targets --all-features -- -D warnings

fmt:
    cargo fmt

deny:
    cargo deny check licenses

sim:
    cargo run --bin simgen
