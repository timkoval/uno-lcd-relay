set shell := ["bash", "-euo", "pipefail", "-c"]

# Run the host unit and integration tests for the platform-independent core.
test-host:
    cargo test -p uno-relay-core

# Build the ATmega328P firmware ELF (requires the pinned nightly toolchain and avr-gcc).
build-avr:
    cd firmware/uno-lcd-firmware && cargo build --release

# Print flash/SRAM usage for the built firmware.
size:
    avr-size -C --mcu=atmega328p firmware/uno-lcd-firmware/target/avr-none/release/uno-lcd-firmware.elf

# Build and flash/flash-and-run through ravedude (defaults to /dev/ttyACM0, 115200 baud).
flash:
    cd firmware/uno-lcd-firmware && cargo run --release
