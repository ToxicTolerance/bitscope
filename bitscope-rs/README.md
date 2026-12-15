<p align="center">
  <img src="assets/banner.svg" alt="bitscope-rs — open Rust stack for the BitScope Micro" width="100%">
</p>

# bitscope-rs

A modern, open Rust stack for the **BitScope Micro (BS05)** — a clean-room
reimplementation of the proprietary BitLib plus logic-protocol decoders, built
to back a Tauri + nyxcharts DSO/Logic UI.

Target: a full DSO + Logic replacement. This is the foundation layer.

## Workspace

| Crate | What | Status |
|-------|------|--------|
| `bitscope-core` | Device layer: VM protocol, transport, capture types — the "BitLib in Rust" | **✅ logic + analog capture + generators, hardware-validated** |
| `bitscope-decode` | Hardware-independent protocol decoders on captured samples | **UART ✅ (tested)** · SPI/I²C/CAN TODO |
| `bitscope-cli` | `ports`, `connect`, `capture`, `selftest`, `awg` | ✅ |
| `bitscope-ui` | Desktop UI (Tauri + nyxcharts) | scaffold — see below |

`bitscope-core` and `bitscope-ui` sit side by side at the workspace root, so the
device layer and the front end develop independently against a stable API.

## How `bitscope-core` is laid out

Each module has one responsibility, and the layering puts a testable seam
between the protocol and the hardware:

```text
  capture     capture config and sample frames (no device dependency)
     |
    vm        the register protocol
     |
  channel     ByteChannel trait  <-- the seam
     |
 transport    SerialTransport (the only part that knows about USB)
```

Inside `vm`, the *decisions* are pure functions, separate from the I/O that
applies them:

| Module | Responsibility |
|--------|----------------|
| `register` | the register type and value ↔ bytes encoding |
| `map` | register addresses (reference data, no behaviour) |
| `protocol` | command bytes, mode enums, register bit fields |
| `codec` | register writes → the ASCII command string |
| `connection` | framing: echoes, replies, binary blocks |
| `device` | model identification and per-model constants |
| `logic` | logic capture: `LogicPlan` (pure) + execution |
| `generator` | clock + AWG: `AwgPlan`/`ClockPlan` (pure) + execution |
| `scope` | the `BitScope` facade |

Because `vm` depends on the `ByteChannel` trait rather than the serial port,
the whole protocol is exercised in unit tests against a scripted fake device —
including the handshake, the wire encoding, trace-mode selection, trigger bit
packing, timeout limits and the AWG frequency solver. That is why the test count
is what it is without any hardware attached.

## The VM port (done)

`bitscope-core::vm` is a faithful Rust port of the BitScope VM protocol from
**[`jonathanhogg/scopething`](https://github.com/jonathanhogg/scopething)**
(pure-Python, reverse-engineered from BitScope's published VM spec VM01B). Every
register address, dtype, enum value, command byte and the `set_registers` wire
encoding corresponds one-to-one to a line in scopething — so the ASCII command
strings this crate puts on the wire are byte-for-byte what the proven Python
stack sends. Nothing is guessed, and the shipped BitLib binary is not touched.

What's implemented and **validated on a real Micro (revision `BS000501`)**:

- **`connect`** — `!` reset (the VM auto-bauds off that byte) + `?` identify,
  parsing the revision banner into [`Model`].
- **`capture_logic`** — picks a Logic/LogicFast/LogicShot mode from the target
  rate, configures registers, arms a triggered trace (or free-runs on the auto
  timeout), polls status, reads the buffer write address, and dumps the packed
  logic buffer into a `LogicCapture` (one `u32`/sample, bit `c` = channel `c`).
- **`start_clock` / `stop_clock`** — the on-board clock generator, used by the
  wiring-free self-test below.
- **`start_waveform` / `stop_waveform`** — the analog arbitrary waveform
  generator (sine / triangle / exponential / square, 0–3.3 V), via the wavetable
  synthesize → translate → clock → enable sequence (`Y`/`X`/`Z`/`U`).
- **`capture_analog`** — oscilloscope capture on one or both analog channels:
  all four single-channel modes plus the two-channel "chop" modes, both sample
  widths, level triggering and a programmable ADC window.

All four protocol areas — logic capture, analog capture, the clock generator and
the AWG — are implemented. The remaining gaps are the **mixed** analog+logic
trace modes and a **per-device analog calibration** run (see below).

The golden wire-encoding is locked down by unit tests (`set_registers` output
checked byte-for-byte against scopething); `selftest` closes the loop on real
hardware by driving a known square wave onto logic channel 5 and recovering its
frequency from the capture (≈0.1% error — see below).

## Build & test

```sh
cargo test --workspace      # 102 tests, no hardware needed
cargo run -p bitscope-cli -- ports
cargo run -p bitscope-cli -- selftest COM4   # wiring-free hardware check
```

On **Windows**, the MSVC build needs the Visual C++ libraries on `LIB`. If
`cargo` fails with `LNK1104: cannot open file 'msvcrt.lib'`, run it from a
"Developer Command Prompt for VS" (or `vcvarsall.bat x64` first) so `LIB` is
set. The `serialport` dependency has its Linux `libudev` feature disabled for
portability (irrelevant on the Micro's Windows host). Re-enable it for rich USB
enumeration on Linux.

## Capture from the CLI

```sh
# Free-run logic capture; prints per-channel activity.
bitscope capture COM4 --rate 1000000 --samples 4096

# Capture logic channel 0 and UART-decode it (8N1, auto-baud) — e.g. a boot log.
bitscope capture COM4 --rate 4000000 --samples 8192 --channel 0 --uart

# Trigger on a rising edge of channel 0 instead of free-running.
bitscope capture COM4 --channel 0 --trigger rising
```

## Analog capture (oscilloscope)

```sh
# Channel A, 100 kS/s, with an ASCII sparkline of the waveform.
bitscope analog COM4 --rate 100000 --samples 2048

# Both channels (interleaved — each gets half the samples and half the rate).
bitscope analog COM4 --channels AB

# Narrow the ADC window for better resolution, and trigger on a level.
bitscope analog COM4 --low 0 --high 3.3 --trigger rising --level 1.65
```

The mode is chosen automatically from the requested rate: the 2-byte
higher-resolution "macro" modes where they fit, falling back to 1-byte modes
when the rate is too fast or the capture too deep for the halved buffer.

**Validated on the device** across every mode. Two independent cross-checks give
confidence in the conversion math: the 2-byte big-endian path and the 1-byte
path agree on a steady input to within 16 mV, and a narrow (0–3.3 V) window
agrees with the wide default window to within 5 mV despite completely different
programmed DAC values.

### The calibration caveat

Voltages are **approximate**. Mapping a wanted voltage range onto the ADC's DAC
pair needs per-device calibration coefficients; `AnalogParams::x1` ships
scopething's generic x1-probe defaults, which give a correctly-shaped,
plausibly-scaled waveform but not a calibrated voltage axis. scopething derives
real coefficients by measuring its own 3.3 V clock output against the analog
inputs — that routine is not ported yet.

Note also that there is **no internal analog loopback**: driving the clock
generator while capturing channel A raises the signal only from 3 mV to 53 mV
pk-pk, which is crosstalk, not the real 3.3 V square wave. Verifying the analog
path against a known signal (or running a calibration) therefore needs a wire
from a known source into the analog input.

## Signal generation

The Micro is also a source. Both generators are ported:

```sh
# Analog AWG: 1 kHz sine, full 0–3.3 V, held for 5 s then stopped.
bitscope awg COM4 --freq 1000 --wave sine

# Other shapes and a custom range; --seconds 0 leaves it running.
bitscope awg COM4 --freq 440 --wave triangle --low 0.5 --high 2.5 --seconds 0
bitscope awg COM4 --stop
```

**Reaching higher frequencies.** The VM plays `nwaves` cycles from a `size`-point
buffer at one point per `clock` tick, so the achievable set is
`40 MHz * nwaves / size / clock`. Two knobs set the reachable range:

- `--min-samples <n>` — wavetable points per cycle (default 50). The ceiling is
  `40 MHz / (n * 33)`: ~24 kHz at 50 points, ~100 kHz at 12, ~400 kHz at 3.
  Fewer points means a coarser shape — fine for a square, less so for a sine.
- `--max-error <fraction>` — tolerance when no exact solution exists (default
  `1e-4`). Exact hits get sparse up high, so loosen this to reach further.

```sh
bitscope awg COM4 --freq 100000 --wave square --min-samples 8  --max-error 0.01
bitscope awg COM4 --freq 400000 --wave square --min-samples 3  --max-error 0.02
```

Verified on the device: 100 Hz – 100 kHz solve **exactly**; 400 kHz lands within
0.02%. Note the AWG drives its own analog pin, so `selftest` cannot confirm it
electrically without wiring — jumper the AWG output to a logic input (e.g. L0)
and `selftest` will detect the square wave and report its measured frequency.

## Decoder quick use

```rust
use bitscope_decode::{decode_uart_channel, UartConfig};
// cap: bitscope_core::capture::LogicCapture from a BitScope capture
let d = decode_uart_channel(&cap, /*channel=*/0, &UartConfig::default())?; // 8N1, auto-baud
println!("{}", d.to_text()); // e.g. the MT8512 boot log
```

## The UI

`bitscope-ui` is a scaffold: the crate and its place in the workspace exist, but
no framework is pinned yet. The open decision is how to host a wgpu render
surface in a Tauri window — a native child surface (fast, fiddly per-OS
plumbing) or a webview canvas (simpler, extra compositing hop). That choice
shapes the whole crate, so it should be settled by a thin vertical slice (one
surface drawing live samples from `capture_logic`) before any UI is built on
top. See `bitscope-ui/src/lib.rs` for the detail.

## Next steps (in order)

1. ~~Port the VM register map~~ — **done & hardware-validated** (`selftest`
   passes on the Micro; logic capture + UART decode wired through the CLI).
2. Prove the spine against the Echo Dot: wire the Micro to the MT8512 UART TX
   pad and run `bitscope capture <port> --channel <c> --uart` → real boot log.
   (The decode path is already proven on synthetic data and the capture path on
   the clock loopback; this is the remaining real-signal step.)
3. ~~Port the analog capture path~~ — **done & hardware-validated**.
4. **Analog calibration.** Port scopething's `calibrate()` so the voltage axis
   is accurate rather than approximate. Needs a wire from a known source (the
   AWG or clock output) into the analog input — there is no internal loopback.
5. nyxcharts render surface in a Tauri shell (prototype the wgpu-into-Tauri
   surface early — it's the main integration risk).
6. More decoders (SPI, I²C), mixed analog+logic trace modes, spectrum.

## Licence

MIT OR Apache-2.0.
