set shell := ["bash", "-euo", "pipefail", "-c"]

chip := "STM32F407VE"
elf := "target/thumbv7em-none-eabihf/release/r550-firmware"

# List recipes
default:
    @just --list

# Install the git hooks defined in cog.toml
setup:
    cog install-hook --all --overwrite

# Format all files
fmt:
    treefmt

# Fail if any file is not formatted
fmt-check:
    treefmt --ci

# Check spelling
typos:
    typos

# Lint firmware for the MCU and core logic for the host
lint:
    cargo clippy --locked --workspace --exclude r550-viz -- -D warnings
    cargo clippy --locked -p r550-core --target host-tuple --all-targets -- -D warnings
    cargo clippy --locked -p r550-viz --target host-tuple --all-targets -- -D warnings

# Check each crate for its own target, with JSON diagnostics for rust-analyzer
ra-check:
    #!/usr/bin/env bash
    set -euo pipefail
    args=(--keep-going --message-format=json)
    status=0
    cargo check "${args[@]}" --workspace --exclude r550-viz || status=$?
    cargo check "${args[@]}" -p r550-core -p r550-viz --target host-tuple --all-targets
    exit "$status"

# Run host unit tests
test:
    cargo test --locked -p r550-core -p r550-viz --target host-tuple

# Build everything for the MCU
build:
    cargo build --locked --workspace --exclude r550-viz --release

# Check advisories, licenses, bans and sources
deny:
    cargo deny check

# Run every check that needs no hardware
check: fmt-check typos lint test build deny

# Show live data in Rerun, for example: just viz /dev/ttyACM0
viz *args:
    cargo run --locked -p r550-viz --profile viz --target host-tuple -- {{ args }}

# Show a simulated drive in Rerun, no robot needed
viz-sim *args:
    cargo run --locked -p r550-viz --example simulate --profile viz --target host-tuple | just viz - {{ args }}

# Regenerate urdf/ from the vendor STEP file
urdf:
    FREECAD_USER_HOME="$(mktemp -d)" QT_QPA_PLATFORM=offscreen nix develop .#cad -c freecad tools/step_to_urdf.py

# Flash over ST-Link and stream defmt logs
flash:
    cargo run --locked -p r550-firmware --release

# Stream logs from already running firmware
attach:
    probe-rs attach --chip {{ chip }} {{ elf }}

# Create a release commit, tag and changelog entry
release:
    cog bump --auto
