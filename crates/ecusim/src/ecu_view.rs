//! What the ECU itself holds, read from its RAM: its stored fault codes and
//! a few of its own measurements. Addresses are from the non-immobiliser
//! GK 2.0 dump, found by following its `18` (ReadDTCsByStatus) handler
//! (emulator-derived); with another dump the values may be wrong.
//!
//! Fault memory: `C438` holds the number of stored codes and `CA7A..` the
//! fault path of each. Path `p` has a 14-byte record at `C43A + 14 p`; its
//! first byte is the status the ECU reports over KWP (bit 6 set while the
//! fault is present) and its low nibble picks the code variant: 1, 2 or
//! other select the word at offset 0, 2 or 4 of the path's row in a ROM
//! table at data address 0x46C4 (flash 0x506C4), rows 0x16 bytes apart.

use ecuc167::cpu::Cpu;

const COUNT: u32 = 0xC438;
const PATHS: u32 = 0xCA7A;
const RECORDS: u32 = 0xC43A;
const RECORD_LEN: u32 = 14;
const CODE_TABLE: u32 = 0x506C4;
const CODE_ROW: u32 = 0x16;

/// One stored fault code.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Stored {
    /// "P0118" etc.
    pub code: String,
    /// The status byte the ECU reports with it.
    pub status: u8,
}

impl Stored {
    /// The fault is present now (not only remembered).
    pub fn present(&self) -> bool {
        self.status & 0x40 != 0
    }
}

/// Whether this dump has the layout these addresses come from: its
/// fault-path table must start with the throttle (P0123) and have the
/// coolant sensor (P0118) as path 9.
pub fn layout_known(cpu: &Cpu) -> bool {
    cpu.peek16(CODE_TABLE) == 0x0123 && cpu.peek16(CODE_TABLE + 9 * CODE_ROW) == 0x0118
}

/// The ECU's stored fault codes, in its own order.
pub fn stored_codes(cpu: &Cpu) -> Vec<Stored> {
    let n = cpu.peek8(COUNT) as u32;
    if n > 32 {
        return Vec::new(); // not this dump's layout
    }
    (0..n)
        .map(|i| {
            let path = cpu.peek8(PATHS + i) as u32;
            let status = cpu.peek8(RECORDS + RECORD_LEN * path);
            let offset = match status & 0x0f {
                1 => 0,
                2 => 2,
                _ => 4,
            };
            let raw = cpu.peek16(CODE_TABLE + CODE_ROW * path + offset);
            Stored {
                code: dtc_name(raw),
                status,
            }
        })
        .collect()
}

/// SAE code text for a two-byte DTC (top two bits are the letter).
pub fn dtc_name(raw: u16) -> String {
    let letter = ['P', 'C', 'B', 'U'][(raw >> 14) as usize];
    format!("{letter}{:04X}", raw & 0x3fff)
}

/// The ECU's own measurements (the values behind its `21 01` block):
/// (engine speed rpm, road speed km/h, coolant °C, battery V).
pub fn readings(cpu: &Cpu) -> (u16, u8, f64, f64) {
    (
        cpu.peek16(0xE354),
        cpu.peek8(0xCBB6),
        cpu.peek8(0xCB9C) as f64 * 0.75 - 48.0,
        cpu.peek8(0xF8A4) as f64 * 0.101_562_5,
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn code_names() {
        assert_eq!(dtc_name(0x0118), "P0118");
        assert_eq!(dtc_name(0x4200), "C0200");
        assert_eq!(dtc_name(0x9346), "B1346");
    }
}

/// Where the ECU copies its `21 01` block from: one RAM address per byte,
/// a table in flash (found by its first entry F8A4, the battery, and entry
/// 19 E354, engine speed; GK 2.0 2003 SIMK41).
const BLOCK_TABLE: u32 = 0x11204;

/// A byte of the ECU's `21 01` block, read through its address table.
fn block_byte(cpu: &Cpu, offset: u32) -> u8 {
    cpu.peek8(cpu.peek16(BLOCK_TABLE + 2 * offset) as u32)
}

fn block_u16(cpu: &Cpu, offset: u32) -> u16 {
    u16::from_le_bytes([block_byte(cpu, offset), block_byte(cpu, offset + 1)])
}

/// What the ECU commands, for the closed-loop engine model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Outputs {
    /// Injection time per injection, ms.
    pub injection_ms: f64,
    /// Ignition advance, degrees BTDC.
    pub advance_deg: f64,
    /// Idle air valve duty, %.
    pub idle_air_pct: f64,
    /// Target idle speed, rpm.
    pub target_idle: f64,
}

/// The ECU's commanded fuel, spark and idle air (mapped dump only).
pub fn outputs(cpu: &Cpu) -> Option<Outputs> {
    if !layout_known(cpu) || cpu.peek16(BLOCK_TABLE) != 0xF8A4 {
        return None;
    }
    Some(Outputs {
        injection_ms: block_u16(cpu, 42) as f64 * 0.004,
        advance_deg: 72.0 - block_byte(cpu, 30) as f64 * 0.375,
        idle_air_pct: block_u16(cpu, 57) as f64 * 0.00153,
        target_idle: block_u16(cpu, 21) as i16 as f64,
    })
}

/// The routine every fault monitor calls with its verdict (R12: the path's
/// record at `RECORDS + RECORD_LEN * path`, R13: its code-table row; CA66
/// nonzero is assumed to be a failure, its value the kind)
/// [emulator-derived, GK 2.0 2003 dump].
pub const REPORT_ROUTINE: u32 = 0x7_269E;

/// Print one monitor verdict: ECU time, path, its code, CA66 and the
/// record's status byte before the call.
pub fn trace_report(cpu: &Cpu, fcpu: u64) {
    if !layout_known(cpu) {
        return;
    }
    let record = cpu.gpr(12) as u32;
    let path = record.wrapping_sub(RECORDS) / RECORD_LEN;
    let code = cpu.peek16(CODE_TABLE + CODE_ROW * path);
    eprintln!(
        "report t={:.2} path={path} code=P{code:04X} ca66={} status={:02X}",
        cpu.cycles as f64 / fcpu as f64,
        cpu.peek8(0xCA66),
        cpu.peek8(record),
    );
}

/// The ECU's EVAP commands: purge valve duty (0-1; the CC11 interrupt's
/// software PWM on P2.11, open for FB9A of 12,500 ticks), whether the
/// canister vent is shut (the CC21 software PWM on P8.5: FB9C 99 open, 24,899
/// shut, set by the leak test from its phase 4), and the leak test's phase
/// (C9A9: 1-3 baseline, 4-6 sealed with the purge shut (P0441), 7-8 purge
/// pulls a vacuum (P0455, P0457), 9-10 decay (P0442, P0456), 11-12 vent
/// open again (P0449), 13 done). The test runs at idle with the car stopped
/// [emulator-derived, GK 2.0 2003 dump; checked with ECUSIM_TRACE_REPORTS].
pub fn evap(cpu: &Cpu) -> Option<(f64, bool, u8)> {
    if !layout_known(cpu) || cpu.peek16(BLOCK_TABLE) != 0xF8A4 {
        return None;
    }
    let purge = (cpu.peek16(0xFB9A) as f64 / 12_500.0).clamp(0.0, 1.0);
    let vent_shut = cpu.peek16(0xFB9C) > 12_500;
    Some((purge, vent_shut, cpu.peek8(0xC9A9)))
}
