# AGENTS.md

## Project overview

Pure Rust firmware for the WHEELTEC R550 three-wheel omni robot. The controller is the C30D board (REV 1.0) with an STM32F407VET6: Cortex-M4F at 168 MHz, 512 KiB flash, 128 KiB SRAM plus 64 KiB CCM RAM.

The firmware drives the wheels in closed loop, estimates attitude and odometry, takes commands from a PS2 pad, an RC receiver, the Bluetooth app, three serial ports and CAN, shows status on the OLED and has a power-on self-test. `docs/protocol.md` describes the serial link to the Raspberry Pi. SLAM runs on the Raspberry Pi, not on this MCU.

- `crates/core` (`r550-core`): hardware-independent `no_std` logic such as kinematics, PID, attitude estimation and protocol codecs. Unit-tested on the host.
- `crates/firmware` (`r550-firmware`): Embassy application and board support. `src/board.rs` owns the clock setup.
- `docs/c30d-v1_0.md`: schematic summary (Chinese) and the source of truth for pins. Check it against the schematic in `docs/vendor/` when in doubt.

## Setup

- Every tool comes from `flake.nix`. Run `direnv allow` once, or prefix commands with `nix develop -c`.
- Do not install tools with `cargo install` or `rustup`. The Rust version is pinned in `rust-toolchain.toml`.
- Nix ignores untracked files: `git add` new files that the flake reads.
- Run `just setup` once per clone to install the git hooks.

## Commands

- `just check`: all checks that need no hardware. Run it before finishing any change.
- `just test`: host unit tests. One test: `cargo test -p r550-core --target host-tuple <name>`.
- `just lint`, `just fmt`, `just build`: individual steps.
- `just flash`: flash over ST-Link and stream logs. It needs a connected board, so run it only when the user asks.

The default Cargo target is `thumbv7em-none-eabihf`; host commands need `--target host-tuple`.

## Hardware constraints

Timer allocation is fixed by the board routing:

| Timer | Use | Pins |
| --- | --- | --- |
| TIM1 | Motor C and D PWM | PE11/PE9, PE14/PE13 |
| TIM2 | Encoder A | PA15/PB3 |
| TIM3 | Encoder B | PB4/PB5 |
| TIM4 | Encoder C | PB6/PB7 |
| TIM5 | Encoder D | PA0/PA1 |
| TIM8 | RC receiver capture on J1, J2, J4, J5 | PC6, PC7, PC8, PC9 |
| TIM9 | Motor B PWM | PE5/PE6 |
| TIM10, TIM11 | Motor A PWM | PB8, PB9 |
| TIM12 | Embassy time driver | none |

- Never enable another `time-driver-*` feature: every other candidate timer is in use. As a result, servos J6 and J7 (PB14/PB15) have no independent hardware PWM.
- PB8/PB9 can also map to TIM4. Do not use that mapping; TIM4 is encoder C.
- PA13/PA14 are SWD. Never reconfigure them.
- CCM RAM is not reachable by DMA. Do not place DMA buffers there.
- On REV 1.0, PD3 reads the enable switch SW3, and the buzzer (net `ON`) reaches only H1 pin 4, not the MCU: PA8 drives it only with H1-2 jumpered to H1-4. WHEELTEC sample code for C30D V2.0 targets another board revision, so check pins against `docs/`.

## Architecture rules

- Put logic that does not touch a peripheral in `r550-core` and test it there.
- Run the motor control loop on a high-priority `InterruptExecutor`. Communication and logging belong on the thread-mode executor.
- Tasks on one executor are cooperative: never block or compute for long without an `.await`.
- Motors must stop when commands time out, on every command source.

## Code style

- `just fmt` decides formatting. Clippy warnings are errors.
- Code, comments, documentation and commits are in English. The existing schematic summary stays in Chinese.
- Put units in names or types, for example `battery_mv` or `Hertz`.
- `r550-core` forbids `unsafe`. In the firmware, explain every `unsafe` block with a `// SAFETY:` comment.
- Use `defmt` for logging. Do not use `core::fmt` in the firmware.
- No heap allocation.

## Testing

- Cover new `r550-core` behavior with host unit tests.
- Firmware changes must pass `just check`. Say explicitly when a change was not tested on hardware.

## Commits and releases

- Make atomic commits: each commit holds exactly one logical change. Split features, fixes, refactors, tooling and documentation into separate commits.
- Keep tests and documentation in the commit of the change they describe. Every commit must leave the project buildable.
- Every commit, including the first one, follows Conventional Commits: `type(scope): description`, in English, for example `feat(firmware): add encoder driver`. `cog check` must pass.
- Mark breaking changes with `!` or a `BREAKING CHANGE:` footer.
- Versions follow SemVer. `just release` runs the checks, bumps the version, writes `CHANGELOG.md`, commits and tags. Never edit the version or `CHANGELOG.md` by hand.
- Do not commit, release or push unless the user asks.

## Safety

- Motor code can move the robot. Before running it on hardware, ask the user to lift the wheels off the ground.
