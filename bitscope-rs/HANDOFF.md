# Handoff — continue on PC

Everything from the session, in one place. Two tracks: the **BitScope Rust UI**
project (this repo) and the **Echo Dot 4th-gen rooting** recon that started it.

---

## 0. Quick start

```sh
cd bitscope-rs
cargo test --workspace     # 102 tests pass, no hardware needed
cargo run -p bitscope-cli -- ports
cargo run -p bitscope-cli -- selftest COM4   # wiring-free hardware check
```

Layout: one workspace, crates flat at the root — `bitscope-core` (device layer)
and `bitscope-ui` (front-end scaffold) side by side, plus `bitscope-decode` and
`bitscope-cli`. `bitscope-software/` holds the vendor BitScope installers as
reference material and is not built.
Rust 1.75+. On Linux, `serialport`'s libudev feature is off (portability);
re-enable in the root `Cargo.toml` for rich USB enumeration. Irrelevant on
Windows (the Micro's host) — but on Windows see the LIB/`msvcrt.lib` build note
under §1 if `cargo` fails to link.

---

## 1. BitScope-rs — state & next steps

Goal: full **DSO + Logic replacement**, native desktop **Rust + Tauri**, render
via your **nyxcharts** (wgpu). This repo is the foundation layer.

### Built & verified
- `bitscope-decode::uart` — complete, 5 passing tests. 5–9 data bits,
  none/even/odd parity, 1/1.5/2 stop, LSB/MSB, inverted lines, auto-baud from
  shortest symbol. `Decoded::to_text()` → boot log as string.
- `bitscope-core::{transport, capture}` — real serial channel + hardware-free
  capture types (`LogicCapture`, `channel_levels`, etc.).

### The gating task: port the VM register map — DONE (hardware-validated)
`bitscope-core::vm` is now a faithful port of **`jonathanhogg/scopething`**
(pure-Python, open, reverse-engineered) — no register values guessed, BitLib not
decompiled. All three pieces are in and verified against the connected Micro
(revision `BS000501`):
1. **Identify handshake** → `BitScope::connect`: `!` reset (the VM auto-bauds off
   that byte) + `?` identify, parsing the banner into `Model`. Confirmed: real
   Micro reports `BS000501` → `Model::Micro`.
2. **Register writes** → `reg` module holds the real addresses/dtypes;
   `build_set_registers` reproduces scopething's address-pointer/`z`/`n`/`[`/`s`
   wire encoding **byte-for-byte** (locked by 8 golden unit tests).
3. **Trace command + buffer dump** → `capture_logic`: picks Logic/LogicFast/
   LogicShot from the rate, arms a triggered trace (or free-runs on the auto
   timeout), polls status, reads the write address, dumps the packed logic
   buffer into `LogicCapture` (one `u32`/sample, bit c = channel c).

**Validation done without external wiring:** `bitscope selftest COM4` drives the
on-board clock generator (ported `start_clock`/`stop_clock`) at 100 kHz onto
logic channel 5, captures at 4 MHz, and recovers 100 kHz to ~0.1% — proving reset,
identify, register encoding, trace, buffer dump AND sample-timing fidelity.

Remaining real-signal validation (needs the bench): wire the Micro to a known
UART source and run `bitscope capture <port> --channel <c> --uart`. The decode
path is already unit-tested; this just confirms it on live bytes.

Build note (Windows): this box's VS 18 Insiders `vcvarsall.bat` is broken and
the MSVC install ships only the `onecore` CRT libs, so a bare `cargo` fails with
`LNK1104: msvcrt.lib`. Fix = set `LIB` to
`...\VC\Tools\MSVC\<ver>\lib\onecore\x64` + the Win10 SDK `ucrt\x64` and `um\x64`
dirs (a Developer Command Prompt does this on a healthy install).

### Signal generation — also ported
Both of the Micro's generators now work:
- **Clock generator** (`start_clock`/`stop_clock`) — digital square wave on the
  channel-5 pin. This is what `selftest` uses.
- **Analog AWG** (`start_waveform`/`stop_waveform`) — sine/triangle/exponential/
  square, 0–3.3 V, via the wavetable synthesize→translate→clock→enable sequence
  (`Y`/`X`/`Z`/`U`). CLI: `bitscope awg COM4 --freq 1000 --wave sine`.

Frequency range needs the `--min-samples`/`--max-error` knobs: the default 50
points/cycle caps out at ~24 kHz (`40 MHz / (points × 33)`). Verified on the
device: 100 Hz–100 kHz exact, 400 kHz within 0.02% at `--min-samples 3
--max-error 0.02`.

**Caveat:** the AWG drives its own analog pin, so it is *not* digitally
observable — `selftest`'s AWG stage confirms the command sequence is accepted
but cannot confirm the waveform electrically. Jumper the AWG output to a logic
input (e.g. L0) and re-run `selftest`; the stage auto-detects the square wave on
that channel and reports its measured frequency. Worth doing once on the bench.

### Analog capture — also ported & validated
`bitscope analog COM4 --rate 100000 --samples 2048` works, with an ASCII
sparkline. One or both channels (two interleave via the "chop" modes, halving
each channel's rate and sample count), automatic mode selection across all four
single-channel modes, both sample widths, level triggering, programmable ADC
window.

Cross-validated on the device: the 2-byte big-endian path and the 1-byte path
agree on a steady input within 16 mV, and a narrow 0–3.3 V window agrees with
the wide default window within 5 mV — two different encodings and two different
DAC programmings converging, which is good evidence the conversion is right.

**Two caveats:**
- **Voltages are approximate.** `AnalogParams::x1` holds scopething's generic
  x1 defaults. A calibrated voltage axis needs scopething's `calibrate()` run,
  which is not ported.
- **No internal analog loopback.** Driving the clock generator while capturing
  channel A lifts the signal only 3 mV → 53 mV pk-pk: crosstalk, not the real
  3.3 V square wave. So calibration (and any real analog verification) needs a
  wire from the AWG or clock output into the analog input. Worth doing once on
  the bench, alongside the AWG jumper check.

### After the spine works
- `bitscope capture --uart` → real MT8512 boot log (ties both tracks together) —
  capture + decode are both ready; just needs the TX pad wired.
- **Analog calibration** (above) — the main remaining accuracy gap.
- Mixed analog+logic trace modes (the `Mixed*` rows of the capture table).
- **nyxcharts → Tauri render surface.** Prototype the wgpu-into-Tauri window
  early — native child-surface vs webview canvas is the main integration risk.
- More decoders (SPI, I²C, CAN), triggering UI, spectrum, AWG.

### Decoder usage
```rust
use bitscope_decode::{decode_uart_channel, UartConfig};
let d = decode_uart_channel(&cap, 0, &UartConfig::default())?; // 8N1, auto-baud
println!("{}", d.to_text());
```

### BitScope software / SDK references
- Windows GUI suite (DSO 2.8, Logic, BitLib): element14 file **150615**
  `https://community.element14.com/products/manufacturers/bitscope/m/files/150615/download`
  (free element14 login required). Linux 2.8: file **150877**.
- You already uploaded the Windows zip; its inner files are NSIS installers
  (`InstallLibrary.exe`, …) — BitLib headers inside give only the C API surface,
  not the protocol.
- SDK options: BitLib (`bitscope-library_2.0.FE26B`), `codenio/bitscope` (Py
  wrapper over BitLib), `jonathanhogg/scopething` (pure-Py, no blob — the port
  source).

---

## 2. Echo Dot 4th gen (ball) — rooting recon

### The device
- **Echo Dot 4th gen**, model **B7W64E**, FCC **2ALXK-2768**, processor board
  **30-005605 REV 01**, mic board **30-005669 REV 01**.
- Not the 3rd gen (fabric puck, `donut`/D9N29T). The echo-dot-assist project is
  3rd-gen only.

### Confirmed silicon (read off the boards)
- **SoC:** MediaTek **MT8512BAAV** (12 nm, dual-core A53 @ 2 GHz + AZ1 Neural
  Edge). `U1`, crystal `Y1` beside it.
- **RAM:** SK hynix **H9HCNNN4GUML** = 4 Gbit = **512 MB** LPDDR4 (`U3`).
- **Wi-Fi/BT:** MediaTek **MT7653BSN** (`U5`), 26 MHz xtal.
- **PMIC:** MediaTek **MT6398AN**. **Amp:** TI **TAS5805M**. **Mic ADC:** TI
  **TLV320ADC5140**.
- **Flash:** likely Kioxia eMMC/NAND (~8 GB) — confirm on your unit; not
  cleanly read in public teardowns of the Dot.

### Unlock status (the wall)
No public bootloader unlock exists for the MT8512-class Dots. amonet (biscuit/
MT8163) and kamakiri (donut) are older-SoC BootROM exploits; MT8512 is a
generation past them. Confirmed again by the `jxlarrea/lineageos-echo-kiosk-
satellite` maintainer (issue #8, Oct 2026): 4th/5th gen are not unlocked. So
step 1 is original hardware exploitation, not a port.

### The 6-pin under-foot header
Pinout **not public**. Brian Dorey labels it the "USB debug header." Working
hypothesis: same 2 mm 3×2 USB arrangement as the donut's flashing test points —
confirm empirically, don't wire from assumption. (Gemini's numbered pinout was
fabricated; `mtk-su` is a software temp-root, not a BROM tool — the BROM tool is
`mtkclient`.)

### Probing plan (bench)
1. **GND** — continuity to shield cans.
2. **VBUS/VCC** — standing ~5 V / ~1.8 V. SoC I/O is likely **1.8 V** — meter
   the idle line before wiring anything 3.3 V.
3. **UART TX** — idle-high pad that bursts at power-on. MediaTek default often
   **921600 8N1**, fallback 115200. Non-destructive; read the preloader/LK
   banner first. Candidate zones: `P9/P10/P11` and `TP82–97` near the SoC.
4. **USB D+/D-** — remaining differential pair → `mtkclient` for a BROM
   handshake. Forcing BROM usually needs a flash data pad (eMMC DAT/CLK) pulled
   to GND at power-on. Note the silkscreened `SHRT14` etc. — probably assembly/
   option links, not boot straps; don't fixate.

### Tools
- **Now:** your **BitScope Micro + PCBite** — find the TX pad and nail the baud
  (BitScope DSO + Logic, decoder set to UART; Logic resets baud to 19200 on
  reopen, re-enter 921600). Don't buy the Bus Pirate — redundant.
- **Later:** **Tigard** (~€42, Mouser.de part `392-TIGARD-V1`, switchable
  1.8 V) for sustained logging, bootloader interaction, and JTAG/SPI-flash
  dumping. Optional €8 FX2 logic analyzer + PulseView (no working BitScope
  sigrok driver, so that's a separate buy if you want it).
- `mtkclient` for the BROM/DA bypass attempt.

### If/when unlocked
The echo-dot-assist concept ports: keep Amazon's `mixer`/`libasp` front end and
`libpryon`, replace only the Alexa client (`PuffinApp`) with a daemon speaking
ESPHome/Wyoming to Home Assistant. On 4th gen you'd re-RE `libmixerAPI.so` /
`libpryon.so` against this board's binaries, and the different mic array/amp may
change the front end.

---

## 3. Order of operations
1. ~~Port scopething → `bitscope-core::vm`~~ **DONE** — VM ported and validated
   on the Micro via `bitscope selftest` (clock loopback, ~0.1% freq error).
   `bitscope capture --uart` is wired and ready for a live signal.
2. Open the Dot; meter the 6-pin header + SoC-adjacent pads; find the UART TX
   pad, then `bitscope capture <port> --channel <c> --uart` to recover the
   MT8512 boot log. (Unblocks the whole rooting question.)
3. Port the analog/DSO capture path; nyxcharts/Tauri render surface prototype.
4. `mtkclient` BROM attempt once you know the USB pads.
