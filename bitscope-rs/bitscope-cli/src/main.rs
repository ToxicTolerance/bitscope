//! Minimal CLI over the bitscope-rs stack.
//!
//! Subcommands:
//!   ports                       list serial ports (candidate BitScopes)
//!   connect <port>              open + identify (reports the model)
//!   capture <port> [options]    arm a logic capture and dump/decode it
//!
//! `capture` options:
//!   --rate <hz>        target logic sample rate      (default 1_000_000)
//!   --samples <n>      number of samples to capture  (default 4096)
//!   --channel <c>      logic channel for --uart/summary (default 0)
//!   --trigger <edge>   rising|falling on --channel   (default: free-run)
//!   --uart             UART-decode --channel and print recovered text
//!   --baud <n>         fix UART baud (default: auto-detect)
//!
//! Example — recover an MT8512 boot log on logic channel 0:
//!   bitscope capture COM4 --rate 4000000 --samples 8192 --channel 0 --uart

use std::process::ExitCode;

use bitscope_core::capture::{
    AnalogChannel, AnalogConfig, AnalogTrigger, CaptureConfig, Edge, LogicCapture, Trigger,
};
use bitscope_core::vm::{AwgConfig, BitScope, Waveform, LOGIC_CHANNEL_COUNT};
use bitscope_decode::{decode_uart_channel, UartConfig};

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("ports") => cmd_ports(),
        Some("connect") => match args.get(1) {
            Some(port) => cmd_connect(port),
            None => usage("connect <port>"),
        },
        Some("capture") => match args.get(1) {
            Some(port) => cmd_capture(port, &args[2..]),
            None => usage("capture <port> [options]"),
        },
        Some("selftest") => match args.get(1) {
            Some(port) => cmd_selftest(port),
            None => usage("selftest <port>"),
        },
        Some("awg") => match args.get(1) {
            Some(port) => cmd_awg(port, &args[2..]),
            None => usage("awg <port> [--freq hz] [--wave shape] [--stop]"),
        },
        Some("analog") => match args.get(1) {
            Some(port) => cmd_analog(port, &args[2..]),
            None => usage("analog <port> [options]"),
        },
        _ => {
            eprintln!("bitscope — usage:");
            eprintln!("  bitscope ports");
            eprintln!("  bitscope connect <port>");
            eprintln!("  bitscope capture <port> [--rate hz] [--samples n] [--channel c]");
            eprintln!("                          [--trigger rising|falling] [--uart] [--baud n]");
            eprintln!("  bitscope selftest <port>");
            eprintln!("  bitscope awg <port> --freq <hz> [--wave sine|triangle|exp|square]");
            eprintln!("                      [--low v] [--high v] [--duty 0..1] [--seconds n]");
            eprintln!("                      [--min-samples n] [--max-error f] [--stop]");
            eprintln!("  bitscope analog <port> [--rate hz] [--samples n] [--channels A|B|AB]");
            eprintln!("                         [--low v] [--high v] [--trigger rising|falling]");
            eprintln!("                         [--level v] [--clock hz]");
            ExitCode::FAILURE
        }
    }
}

fn usage(tail: &str) -> ExitCode {
    eprintln!("usage: bitscope {tail}");
    ExitCode::FAILURE
}

fn cmd_ports() -> ExitCode {
    match bitscope_core::transport::list_ports() {
        Ok(ports) if ports.is_empty() => {
            println!("No serial ports found.");
            ExitCode::SUCCESS
        }
        Ok(ports) => {
            for p in ports {
                match p.vid_pid {
                    // VID 0403 PID 6001 is the FTDI FT232R the Micro uses.
                    Some((0x0403, 0x6001)) => {
                        println!("{}  (USB 0403:6001 — likely BitScope Micro)", p.name)
                    }
                    Some((vid, pid)) => println!("{}  (USB {vid:04x}:{pid:04x})", p.name),
                    None => println!("{}", p.name),
                }
            }
            ExitCode::SUCCESS
        }
        Err(e) => fail(e),
    }
}

fn cmd_connect(port: &str) -> ExitCode {
    match BitScope::connect(port) {
        Ok(bs) => {
            println!("opened {port} (model: {:?})", bs.model());
            ExitCode::SUCCESS
        }
        Err(e) => fail(e),
    }
}

fn cmd_capture(port: &str, opts: &[String]) -> ExitCode {
    // Defaults.
    let mut rate = 1_000_000.0_f64;
    let mut samples = 4096usize;
    let mut channel = 0u8;
    let mut uart = false;
    let mut baud: Option<f64> = None;
    let mut trigger: Option<Edge> = None;

    // Tiny flag parser.
    let mut i = 0;
    while i < opts.len() {
        let next = |i: usize| opts.get(i + 1);
        match opts[i].as_str() {
            "--rate" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    rate = v;
                    i += 1;
                }
                None => return usage("capture ... --rate <hz>"),
            },
            "--samples" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    samples = v;
                    i += 1;
                }
                None => return usage("capture ... --samples <n>"),
            },
            "--channel" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    channel = v;
                    i += 1;
                }
                None => return usage("capture ... --channel <c>"),
            },
            "--trigger" => match next(i).map(String::as_str) {
                Some("rising") => {
                    trigger = Some(Edge::Rising);
                    i += 1;
                }
                Some("falling") => {
                    trigger = Some(Edge::Falling);
                    i += 1;
                }
                _ => return usage("capture ... --trigger rising|falling"),
            },
            "--baud" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    baud = Some(v);
                    i += 1;
                }
                None => return usage("capture ... --baud <n>"),
            },
            "--uart" => uart = true,
            other => {
                eprintln!("error: unknown option {other}");
                return ExitCode::FAILURE;
            }
        }
        i += 1;
    }

    let cfg = CaptureConfig {
        sample_rate_hz: rate,
        samples,
        logic_channels: vec![], // empty → capture all eight channels
        trigger: trigger.map(|edge| Trigger { channel, edge }),
    };

    let mut bs = match BitScope::connect(port) {
        Ok(bs) => bs,
        Err(e) => return fail(e),
    };
    println!("connected to {port} (model: {:?})", bs.model());

    let cap = match bs.capture_logic(&cfg) {
        Ok(cap) => cap,
        Err(e) => return fail(e),
    };
    println!(
        "captured {} samples @ {:.0} Hz ({:.3} ms)",
        cap.samples.len(),
        cap.sample_rate_hz,
        cap.duration_s() * 1e3,
    );

    if uart {
        let mut ucfg = UartConfig::default();
        ucfg.baud = baud;
        match decode_uart_channel(&cap, channel, &ucfg) {
            Ok(d) => {
                println!("UART ch{channel}: detected baud {:.0}", d.baud);
                println!("--- decoded text ---");
                println!("{}", d.to_text());
            }
            Err(e) => {
                eprintln!("uart decode error: {e}");
                return ExitCode::FAILURE;
            }
        }
    } else {
        // Compact summary: transition count per channel, so you can see which
        // line is active before committing to a decoder.
        summarize(&cap, channel);
    }

    ExitCode::SUCCESS
}

/// Drive the arbitrary waveform generator.
///
/// Note that `connect` resets the VM, which also halts a running generator — so
/// `--seconds 0` leaves the AWG running only until the next connect (or unplug).
fn cmd_awg(port: &str, opts: &[String]) -> ExitCode {
    let mut cfg = AwgConfig::default();
    let mut seconds = 5.0_f64;
    let mut stop = false;

    let mut i = 0;
    while i < opts.len() {
        let next = |i: usize| opts.get(i + 1);
        match opts[i].as_str() {
            "--freq" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    cfg.frequency = v;
                    i += 1;
                }
                None => return usage("awg ... --freq <hz>"),
            },
            "--wave" => match next(i).map(String::as_str).and_then(Waveform::parse) {
                Some(w) => {
                    cfg.waveform = w;
                    i += 1;
                }
                None => return usage("awg ... --wave sine|triangle|exp|square"),
            },
            "--low" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    cfg.low = v;
                    i += 1;
                }
                None => return usage("awg ... --low <volts>"),
            },
            "--high" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    cfg.high = v;
                    i += 1;
                }
                None => return usage("awg ... --high <volts>"),
            },
            "--min-samples" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    cfg.min_samples = v;
                    i += 1;
                }
                None => return usage("awg ... --min-samples <n>"),
            },
            "--max-error" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    cfg.max_error = v;
                    i += 1;
                }
                None => return usage("awg ... --max-error <fraction>"),
            },
            "--duty" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    cfg.ratio = v;
                    i += 1;
                }
                None => return usage("awg ... --duty <0..1>"),
            },
            "--seconds" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    seconds = v;
                    i += 1;
                }
                None => return usage("awg ... --seconds <n>"),
            },
            "--stop" => stop = true,
            other => {
                eprintln!("error: unknown option {other}");
                return ExitCode::FAILURE;
            }
        }
        i += 1;
    }

    let mut bs = match BitScope::connect(port) {
        Ok(bs) => bs,
        Err(e) => return fail(e),
    };
    println!("connected to {port} (model: {:?})", bs.model());

    if stop {
        // The reset in connect() has already halted the generator; this also
        // clears the output-enable bit so the pin is left quiet.
        return match bs.stop_waveform() {
            Ok(()) => {
                println!("waveform generator stopped");
                ExitCode::SUCCESS
            }
            Err(e) => fail(e),
        };
    }

    let actual = match bs.start_waveform(&cfg) {
        Ok(f) => f,
        Err(e) => return fail(e),
    };
    let err_pct = (actual - cfg.frequency).abs() / cfg.frequency * 100.0;
    println!(
        "AWG running: {:?} at {actual:.3} Hz (requested {}, error {err_pct:.4}%), {:.2}..{:.2} V",
        cfg.waveform, cfg.frequency, cfg.low, cfg.high
    );

    if seconds > 0.0 {
        println!("holding for {seconds:.1} s...");
        std::thread::sleep(std::time::Duration::from_secs_f64(seconds));
        match bs.stop_waveform() {
            Ok(()) => println!("waveform generator stopped"),
            Err(e) => return fail(e),
        }
    } else {
        println!("left running (next `connect` resets the VM and halts it)");
    }
    ExitCode::SUCCESS
}

/// Capture and summarise an analog (oscilloscope) trace.
///
/// `--clock <hz>` runs the on-board clock generator during the capture, which
/// is useful for checking whether anything is reaching the analog front end.
fn cmd_analog(port: &str, opts: &[String]) -> ExitCode {
    let mut cfg = AnalogConfig {
        sample_rate_hz: 100_000.0,
        samples: 2048,
        channels: vec![],
        voltage_range: None,
        trigger: None,
    };
    let mut low: Option<f64> = None;
    let mut high: Option<f64> = None;
    let mut edge: Option<Edge> = None;
    let mut level = 0.0_f64;
    let mut clock: Option<f64> = None;
    let mut awg: Option<f64> = None;
    let mut awg_wave = Waveform::Sine;

    let mut i = 0;
    while i < opts.len() {
        let next = |i: usize| opts.get(i + 1);
        match opts[i].as_str() {
            "--rate" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    cfg.sample_rate_hz = v;
                    i += 1;
                }
                None => return usage("analog ... --rate <hz>"),
            },
            "--samples" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    cfg.samples = v;
                    i += 1;
                }
                None => return usage("analog ... --samples <n>"),
            },
            "--channels" => match next(i).map(String::as_str) {
                Some(spec) => {
                    let parsed: Option<Vec<AnalogChannel>> = spec
                        .chars()
                        .map(|c| AnalogChannel::parse(&c.to_string()))
                        .collect();
                    match parsed {
                        Some(channels) if !channels.is_empty() => cfg.channels = channels,
                        _ => return usage("analog ... --channels A|B|AB"),
                    }
                    i += 1;
                }
                None => return usage("analog ... --channels A|B|AB"),
            },
            "--low" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    low = Some(v);
                    i += 1;
                }
                None => return usage("analog ... --low <volts>"),
            },
            "--high" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    high = Some(v);
                    i += 1;
                }
                None => return usage("analog ... --high <volts>"),
            },
            "--level" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    level = v;
                    i += 1;
                }
                None => return usage("analog ... --level <volts>"),
            },
            "--trigger" => match next(i).map(String::as_str) {
                Some("rising") => {
                    edge = Some(Edge::Rising);
                    i += 1;
                }
                Some("falling") => {
                    edge = Some(Edge::Falling);
                    i += 1;
                }
                _ => return usage("analog ... --trigger rising|falling"),
            },
            "--clock" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    clock = Some(v);
                    i += 1;
                }
                None => return usage("analog ... --clock <hz>"),
            },
            "--awg" => match next(i).and_then(|v| v.parse().ok()) {
                Some(v) => {
                    awg = Some(v);
                    i += 1;
                }
                None => return usage("analog ... --awg <hz>"),
            },
            "--awg-wave" => match next(i).map(String::as_str).and_then(Waveform::parse) {
                Some(w) => {
                    awg_wave = w;
                    i += 1;
                }
                None => return usage("analog ... --awg-wave sine|triangle|exp|square"),
            },
            other => {
                eprintln!("error: unknown option {other}");
                return ExitCode::FAILURE;
            }
        }
        i += 1;
    }

    // Both bounds must be given together, or neither.
    cfg.voltage_range = match (low, high) {
        (Some(l), Some(h)) => Some((l, h)),
        (None, None) => None,
        _ => return usage("analog ... --low <v> and --high <v> together"),
    };
    if let Some(edge) = edge {
        let channel = cfg.channels.first().copied().unwrap_or(AnalogChannel::A);
        cfg.trigger = Some(AnalogTrigger {
            channel,
            level,
            edge,
        });
    }

    let mut bs = match BitScope::connect(port) {
        Ok(bs) => bs,
        Err(e) => return fail(e),
    };
    println!("connected to {port} (model: {:?})", bs.model());

    // Optionally drive one of the generators during the capture. They share a
    // hardware block, so at most one can run; core enforces that too.
    if clock.is_some() && awg.is_some() {
        eprintln!("error: --clock and --awg cannot both run (shared hardware)");
        return ExitCode::FAILURE;
    }
    if let Some(hz) = clock {
        match bs.start_clock(hz) {
            Ok(actual) => println!("clock generator running at {actual:.1} Hz"),
            Err(e) => return fail(e),
        }
    }
    if let Some(hz) = awg {
        // Lower min_samples than the default so higher frequencies stay
        // reachable in a loopback test without extra flags.
        let awg_cfg = AwgConfig {
            frequency: hz,
            waveform: awg_wave,
            min_samples: 20.0,
            max_error: 0.01,
            ..AwgConfig::default()
        };
        match bs.start_waveform(&awg_cfg) {
            Ok(actual) => println!("AWG running: {awg_wave:?} at {actual:.1} Hz"),
            Err(e) => return fail(e),
        }
    }

    let result = bs.capture_analog(&cfg);
    if clock.is_some() {
        let _ = bs.stop_clock();
    }
    if awg.is_some() {
        let _ = bs.stop_waveform();
    }
    let cap = match result {
        Ok(cap) => cap,
        Err(e) => return fail(e),
    };

    println!(
        "captured {} samples/channel @ {:.0} Hz per channel ({:.3} ms)",
        cap.series.first().map_or(0, |s| s.volts.len()),
        cap.per_channel_rate_hz(),
        cap.duration_s() * 1e3,
    );
    for series in &cap.series {
        let (min, max) = match (series.min(), series.max()) {
            (Some(min), Some(max)) => (min, max),
            _ => {
                println!("  ch{:?}: no samples", series.channel);
                continue;
            }
        };
        println!(
            "  ch{:?}: min {min:+.3} V  max {max:+.3} V  mean {:+.3} V  pk-pk {:.3} V",
            series.channel,
            series.mean().unwrap_or(0.0),
            series.peak_to_peak().unwrap_or(0.0),
        );
        // A frequency derived from a few millivolts of wobble is noise, not a
        // signal, so say so rather than printing a confident-looking number.
        const CREDIBLE_AMPLITUDE_V: f32 = 0.05;
        if let Some(freq) = cap.estimate_frequency(series.channel) {
            let amplitude = series.peak_to_peak().unwrap_or(0.0);
            if amplitude >= CREDIBLE_AMPLITUDE_V {
                println!("          estimated {freq:.0} Hz");
            } else {
                println!(
                    "          estimated {freq:.0} Hz — but {amplitude:.3} V pk-pk is \
                     noise-level; treat as no signal"
                );
            }
        }
        println!("          {}", sparkline(&series.volts, min, max));
    }
    ExitCode::SUCCESS
}

/// Render samples as a one-line ASCII sparkline, so the waveform's shape is
/// visible in a terminal without plotting.
fn sparkline(volts: &[f32], min: f32, max: f32) -> String {
    const RAMP: &[char] = &['_', '.', '-', '~', '=', '+', '*', '#'];
    const WIDTH: usize = 64;
    if volts.is_empty() {
        return String::new();
    }
    let span = (max - min).max(f32::EPSILON);
    // Average each bucket so the line reflects the whole capture, not a slice.
    (0..WIDTH)
        .map(|bucket| {
            let start = bucket * volts.len() / WIDTH;
            let end = (((bucket + 1) * volts.len()) / WIDTH).max(start + 1);
            let slice = &volts[start..end.min(volts.len())];
            let mean = slice.iter().sum::<f32>() / slice.len() as f32;
            let level = ((mean - min) / span * (RAMP.len() - 1) as f32).round() as usize;
            RAMP[level.min(RAMP.len() - 1)]
        })
        .collect()
}

/// Hardware loopback self-test with no external wiring: drive the on-board
/// clock generator at a known frequency onto logic channel 5, capture it, and
/// confirm the recovered frequency matches. This exercises the whole VM spine
/// (reset, identify, register writes, trace, buffer dump) *and* proves sample
/// timing fidelity, not just that bytes come back.
fn cmd_selftest(port: &str) -> ExitCode {
    const CLOCK_HZ: f64 = 100_000.0;
    const RATE_HZ: f64 = 4_000_000.0;
    const SAMPLES: usize = 8192;
    const CLOCK_CHANNEL: u8 = 5;

    let mut bs = match BitScope::connect(port) {
        Ok(bs) => bs,
        Err(e) => return fail(e),
    };
    println!("connected to {port} (model: {:?})", bs.model());

    let actual_clock = match bs.start_clock(CLOCK_HZ) {
        Ok(f) => f,
        Err(e) => return fail(e),
    };
    println!("clock generator running at {actual_clock:.1} Hz on ch{CLOCK_CHANNEL}");

    let cfg = CaptureConfig {
        sample_rate_hz: RATE_HZ,
        samples: SAMPLES,
        logic_channels: vec![], // all channels, so ch5 is included
        trigger: None,
    };
    let cap_result = bs.capture_logic(&cfg);
    // Always try to stop the clock, even if the capture failed.
    let _ = bs.stop_clock();
    let cap = match cap_result {
        Ok(cap) => cap,
        Err(e) => return fail(e),
    };

    let edges = cap.transition_count(CLOCK_CHANNEL);
    println!(
        "captured {} samples @ {:.0} Hz ({:.3} ms), {edges} edges on ch{CLOCK_CHANNEL}",
        cap.samples.len(),
        cap.sample_rate_hz,
        cap.duration_s() * 1e3,
    );

    // 2% tolerance: generous for edge-count quantisation over 8192 samples,
    // tight enough to catch a broken timebase or byte-unpacking bug.
    let clock_ok = match cap.estimate_frequency(CLOCK_CHANNEL) {
        Some(measured) => {
            let error = (measured - actual_clock).abs() / actual_clock;
            println!(
                "measured clock {measured:.0} Hz vs expected {actual_clock:.0} Hz (error {:.2}%)",
                error * 100.0
            );
            error < 0.02
        }
        None => {
            eprintln!("no transitions on ch{CLOCK_CHANNEL} — nothing to measure");
            false
        }
    };
    if clock_ok {
        println!("  clock stage PASS — capture path and sample timing verified.");
    } else {
        eprintln!("  clock stage FAIL — frequency out of tolerance (or no edges seen).");
    }

    // ---- AWG stage ----------------------------------------------------
    // The AWG drives an analog pin, so there is no guaranteed digital loopback.
    // But scopething drops logic ch4 from a capture while the AWG runs, which
    // implies the AWG output is visible on that pin — so a square wave should
    // show up there. Reported per-channel and treated as informational: a miss
    // means "not digitally observable", not necessarily "AWG broken".
    const AWG_HZ: f64 = 50_000.0;
    println!("\nAWG stage: square wave at {AWG_HZ:.0} Hz, looking for it on the logic pins");
    let awg_cfg = AwgConfig {
        frequency: AWG_HZ,
        waveform: Waveform::Square,
        min_samples: 10.0,
        ..AwgConfig::default()
    };
    let awg_actual = match bs.start_waveform(&awg_cfg) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("  AWG start failed: {e}");
            return finish(clock_ok);
        }
    };
    println!("  AWG running at {awg_actual:.1} Hz");
    let awg_cap_result = bs.capture_logic(&cfg);
    let _ = bs.stop_waveform();
    match awg_cap_result {
        Ok(acap) => {
            let mut seen = false;
            for c in 0..LOGIC_CHANNEL_COUNT {
                if let Some(measured) = acap.estimate_frequency(c) {
                    let error = (measured - awg_actual).abs() / awg_actual;
                    let verdict = if error < 0.05 { " <-- matches AWG" } else { "" };
                    println!(
                        "  ch{c}: {} edges → {measured:.0} Hz{verdict}",
                        acap.transition_count(c)
                    );
                    seen = true;
                }
            }
            if !seen {
                println!("  no edges on any logic channel — expected, since the AWG drives its");
                println!("  own analog pin. To verify it electrically, jumper the AWG output to");
                println!("  a logic input (e.g. L0) and re-run: this stage will then detect the");
                println!("  square wave on that channel and report its measured frequency.");
            }
        }
        Err(e) => eprintln!("  AWG-stage capture failed: {e}"),
    }

    finish(clock_ok)
}

/// Print the overall self-test verdict and map it to an exit code.
fn finish(ok: bool) -> ExitCode {
    if ok {
        println!("\nSELFTEST PASS");
        ExitCode::SUCCESS
    } else {
        eprintln!("\nSELFTEST FAIL");
        ExitCode::FAILURE
    }
}

/// Print per-channel activity and a short preview of `channel`'s levels.
fn summarize(cap: &LogicCapture, channel: u8) {
    for c in 0..LOGIC_CHANNEL_COUNT {
        let transitions = cap.transition_count(c);
        if transitions > 0 {
            println!("  ch{c}: {transitions} transitions");
        }
    }
    let levels = cap.channel_levels(channel);
    let preview: String = levels
        .iter()
        .take(64)
        .map(|&b| if b { '1' } else { '0' })
        .collect();
    println!("  ch{channel} first {} samples: {preview}", preview.len());
}

fn fail(e: bitscope_core::Error) -> ExitCode {
    eprintln!("error: {e}");
    ExitCode::FAILURE
}
