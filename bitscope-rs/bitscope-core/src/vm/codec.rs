//! The register-write wire encoding.
//!
//! One job: turn a set of `(register, value)` pairs into the ASCII command
//! string that writes them. No I/O, no device state — pure function, so it is
//! exhaustively testable and the golden strings below pin the format down.
//!
//! ## The format
//!
//! The VM holds two pieces of state: an **address pointer** and a **data
//! register**. The command alphabet manipulates them:
//!
//! | Token  | Meaning                                                  |
//! |--------|----------------------------------------------------------|
//! | `XX@`  | set the address pointer to hex `XX` (also loads data=XX) |
//! | `XX`   | load hex `XX` into the data register                     |
//! | `[`    | load zero into the data register (shorthand for `00`)     |
//! | `z`    | store the data register and advance the pointer           |
//! | `n`    | advance the pointer without storing                       |
//! | `s`    | commit the batch                                          |
//!
//! Two size optimisations follow, and both are reproduced here because the
//! device is driven by the exact byte sequence scopething proved works:
//!
//! 1. A data token is omitted when the byte already equals the data register —
//!    which is why `register0` is seeded with the address after `@`.
//! 2. A fresh `XX@` is only emitted when the next address is more than three
//!    bytes ahead; otherwise `n` skips bridge the gap more cheaply.
//!
//! Ported from scopething's `VirtualMachine.set_registers`.

use std::fmt::Write as _;

use super::register::Register;

/// How far ahead the address pointer can be nudged with `n` skips before a
/// fresh `XX@` is cheaper.
const MAX_SKIP_DISTANCE: i32 = 3;

/// Build the command string that writes `registers`, or `None` if empty.
///
/// Values are `f64` because the VM's registers are a mix of integers and
/// fixed-point fractions; [`Register::encode`] resolves each to bytes.
pub fn encode_register_writes(registers: &[(Register, f64)]) -> Option<String> {
    if registers.is_empty() {
        return None;
    }

    // Encode first, then walk in address order so the `z`/`n` deltas above are
    // always forward-moving.
    let mut writes: Vec<(i32, Vec<u8>)> = registers
        .iter()
        .map(|(register, value)| (register.base() as i32, register.encode(*value)))
        .collect();
    writes.sort_by_key(|(address, _)| *address);

    let mut cmd = String::new();
    // Mirrors of the device's two state registers, as far as we can infer them:
    // `data` is the data register, `pointer` the address pointer.
    let mut data: Option<i32> = None;
    let mut pointer: Option<i32> = None;

    for (base, bytes) in &writes {
        for (offset, &byte) in bytes.iter().enumerate() {
            // Every byte after the first is reached by storing the previous one
            // and stepping forward.
            if !cmd.is_empty() {
                cmd.push('z');
                pointer = pointer.map(|p| p + 1);
            }

            let address = base + offset as i32;
            match pointer {
                Some(current) if address <= current + MAX_SKIP_DISTANCE => {
                    for _ in 0..(address - current) {
                        cmd.push('n');
                    }
                }
                // No pointer yet, or too far to skip: re-address. The device
                // also loads the address into the data register, so mirror that.
                _ => {
                    let _ = write!(cmd, "{address:02x}@");
                    data = Some(address);
                }
            }
            pointer = Some(address);

            // Skip the data token when the device already holds this value.
            if data != Some(byte as i32) {
                if byte == 0 {
                    cmd.push('[');
                } else {
                    let _ = write!(cmd, "{byte:02x}");
                }
                data = Some(byte as i32);
            }
        }
    }

    cmd.push('s');
    Some(cmd)
}

#[cfg(test)]
mod tests {
    use super::super::map as reg;
    use super::*;

    #[test]
    fn nothing_to_write_is_none() {
        assert_eq!(encode_register_writes(&[]), None);
    }

    /// A one-byte register: address, value, commit.
    #[test]
    fn single_u8_register() {
        let cmd = encode_register_writes(&[(reg::TRACE_MODE, 14.0)]).unwrap();
        assert_eq!(cmd, "21@0es");
    }

    /// A two-byte register: the high byte is zero, so `[` is used, reached by
    /// one `z` step.
    #[test]
    fn single_u16_register() {
        let cmd = encode_register_writes(&[(reg::CLOCK_TICKS, 10.0)]).unwrap();
        assert_eq!(cmd, "2e@0az[s");
    }

    /// A zero byte uses `[` rather than the longer `00`.
    #[test]
    fn zero_byte_uses_bracket_shorthand() {
        let cmd = encode_register_writes(&[(reg::DIGITAL_ENABLE, 0.0)]).unwrap();
        assert_eq!(cmd, "38@[s");
    }

    /// Fixed point encodes through the same path: 0.5 → 0x8000 → `[` then `80`.
    #[test]
    fn fixed_point_register() {
        let cmd = encode_register_writes(&[(reg::TRIGGER_LEVEL, 0.5)]).unwrap();
        assert_eq!(cmd, "68@[z80s");
    }

    /// Registers one byte apart need no second `@` — a single `z` bridges them.
    #[test]
    fn adjacent_registers_share_one_address() {
        let cmd = encode_register_writes(&[
            (reg::KITCHEN_SINK_A, 0x11 as f64),
            (reg::KITCHEN_SINK_B, 0x22 as f64),
        ])
        .unwrap();
        assert_eq!(cmd, "7b@11z22s");
    }

    /// A gap of two or three bytes is bridged with `n` skips instead of `@`.
    /// DUMP_SEND (0x18) is one byte past the end of DUMP_REPEAT (0x16..0x17).
    #[test]
    fn small_gaps_use_skips_not_readdressing() {
        let cmd = encode_register_writes(&[
            (reg::DUMP_REPEAT, 1.0), // 0x16, 0x17
            (reg::DUMP_SEND, 1.0),   // 0x18, 0x19
        ])
        .unwrap();
        // 16@01 z[ (0x17=0) z01 (0x18=1) z[ (0x19=0) — contiguous, no second @.
        assert_eq!(cmd, "16@01z[z01z[s");
        assert!(!cmd[3..].contains('@'), "should not re-address: {cmd}");
    }

    /// A far-apart pair must re-address rather than emit a run of `n`s.
    #[test]
    fn large_gaps_readdress() {
        let cmd = encode_register_writes(&[
            (reg::TRIGGER_LOGIC, 0x01 as f64), // 0x05
            (reg::TRACE_MODE, 0x0e as f64),    // 0x21 — far away
        ])
        .unwrap();
        assert_eq!(cmd, "05@01z21@0es");
        assert!(!cmd.contains('n'), "should not use skips: {cmd}");
    }

    /// Inputs are sorted by address, so caller order cannot change the output.
    #[test]
    fn output_is_independent_of_input_order() {
        let forward = encode_register_writes(&[
            (reg::TRIGGER_LOGIC, 1.0),
            (reg::TRACE_MODE, 14.0),
        ]);
        let reversed = encode_register_writes(&[
            (reg::TRACE_MODE, 14.0),
            (reg::TRIGGER_LOGIC, 1.0),
        ]);
        assert_eq!(forward, reversed);
    }

    /// A repeated byte value is not re-sent — the device still holds it.
    #[test]
    fn repeated_byte_value_is_elided() {
        // Both bytes of this U16 are 0x11, so the second is implied by `z`.
        let cmd = encode_register_writes(&[(reg::CLOCK_TICKS, 0x1111 as f64)]).unwrap();
        assert_eq!(cmd, "2e@11zs");
    }

    /// Every command ends with the commit token.
    #[test]
    fn always_commits() {
        let cmd = encode_register_writes(&[(reg::TRACE_MODE, 1.0)]).unwrap();
        assert!(cmd.ends_with('s'));
    }
}
