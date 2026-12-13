//! ROM loading + LoROM/HiROM address mapping, reloc-aware (port of the ROM half of
//! `recompiler/snes65816.py`).
//!
//! Unlike the Python, there is no process-global reloc registry: reloc regions
//! are threaded explicitly (via `DecodeEnv` in later phases) and passed by `&`
//! to the byte-fetch translators here.

use std::io;
use std::path::Path;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
pub enum RomMapping {
    #[default]
    LoRom,
    HiRom,
    /// Map mode $x5: 23-bit ROM address, CPU address bit 23 selects the 4 MiB half.
    ExHiRom,
    /// LoROM pages over 4 MiB: bit 23 inverted into offset bit 22, like ExHiRom.
    ExLoRom,
    Sa1,
    Sdd1ExLoRom,
}

const SDD1_MMC_DEFAULT_PAGES: [usize; 4] = [0, 1, 2, 3];

/// Whole-bank execution-compatible XOR-80 pairs. Never cross low/full HiROM banks.
pub fn execution_mirror_bank(mapping: RomMapping, bank: u32) -> Option<u32> {
    if mapping == RomMapping::HiRom {
        return (!matches!(bank & 0xff, 0x7e | 0x7f | 0xfe | 0xff)).then_some((bank & 0xff) ^ 0x80);
    }
    if mapping == RomMapping::Sa1 {
        return None;
    }
    if matches!(mapping, RomMapping::ExHiRom | RomMapping::ExLoRom) {
        // Bank bit 7 selects the other 4 MiB half: XOR $80 never aliases.
        return None;
    }
    let bank = bank & 0xFF;
    if bank < 0x40 || (0x80..0xC0).contains(&bank) {
        Some(bank ^ 0x80)
    } else {
        None
    }
}

/// Physical HiROM byte aliases. These do not imply identical execution-bank
/// semantics or permit sharing inferred callee exits across low/full banks.
pub fn hirom_bank_aliases(bank: u32, addr: u32) -> Vec<u32> {
    rom_bank_aliases(RomMapping::HiRom, bank, addr)
}

/// True for the full-bank maps ($40-$7D / $C0-$FF are whole 64 KiB pages).
pub fn is_hirom_family(mapping: RomMapping) -> bool {
    matches!(mapping, RomMapping::HiRom | RomMapping::ExHiRom)
}

/// Physical ROM byte aliases of a HiROM-family map, requested bank first.
/// Only banks that reach the same file offset are returned, so on ExHiROM
/// the banks of the other 4 MiB half are never aliases.
pub fn rom_bank_aliases(mapping: RomMapping, bank: u32, addr: u32) -> Vec<u32> {
    let bank = bank & 0xff;
    let addr = addr & 0xffff;
    if !is_hirom_family(mapping) || !is_rom_address(mapping, bank, addr) {
        return Vec::new();
    }
    let offset = rom_offset(mapping, bank, addr);
    let mut result = vec![bank];
    for high in [0, 0x40, 0x80, 0xc0] {
        let candidate = (bank & 0x3f) | high;
        if candidate != bank
            && is_rom_address(mapping, candidate, addr)
            && rom_offset(mapping, candidate, addr) == offset
        {
            result.push(candidate);
        }
    }
    result
}

fn header_score(data: &[u8], base: usize, expected_low_nibble: u8) -> i32 {
    if base + 0x40 > data.len() {
        return -1;
    }
    let mut score = 0;
    if data[base + 0x15] & 0x0F == expected_low_nibble {
        score += 4;
    }
    let reset = u16::from_le_bytes([data[base + 0x3C], data[base + 0x3D]]);
    if reset >= 0x8000 && reset != 0xFFFF {
        score += 2;
    }
    let complement = u16::from_le_bytes([data[base + 0x1C], data[base + 0x1D]]);
    let checksum = u16::from_le_bytes([data[base + 0x1E], data[base + 0x1F]]);
    if checksum ^ complement == 0xFFFF {
        score += 2;
    }
    score
}

/// ExLoROM keeps a LoROM-type header at $407FC0 (map mode $x0, or $x2 without
/// the S-DD1 coprocessor field). It is refused when the normal LoROM header
/// names a coprocessor, so S-DD1 images keep their own bank-switched map.
fn is_exlorom_header(data: &[u8], lorom_score: i32, hirom_score: i32) -> bool {
    let base = 0x407FC0;
    let map_nibble = data[base + 0x15] & 0x0F;
    let coprocessor = data[base + 0x16] >> 4;
    if !(map_nibble == 0 || (map_nibble == 2 && coprocessor != 4)) {
        return false;
    }
    if u16::from_le_bytes([data[base + 0x3C], data[base + 0x3D]]) < 0x8000 {
        return false;
    }
    if data[0x7FD6] >> 4 != 0 && lorom_score > 0 {
        return false;
    }
    header_score(data, base, map_nibble) + 4 > lorom_score.max(hirom_score)
}

pub fn detect_rom_mapping(data: &[u8]) -> RomMapping {
    if data.len() >= 0x8000 && data[0x7fd5] == 0x23 && matches!(data[0x7fd6], 0x34 | 0x35) {
        return RomMapping::Sa1;
    }
    let lorom_score = header_score(data, 0x7FC0, 0);
    let hirom_score = header_score(data, 0xFFC0, 1);
    // ExHiROM keeps its header in the second 4 MiB half and is only a
    // candidate with map mode $x5; it must outscore the other locations.
    if data.len() >= 0x410000 && data[0x40FFD5] & 0x0F == 5 {
        let exhirom_score = header_score(data, 0x40FFC0, 5);
        if exhirom_score > 0 && exhirom_score + 4 > lorom_score.max(hirom_score) {
            return RomMapping::ExHiRom;
        }
    }
    if data.len() >= 0x408000 && is_exlorom_header(data, lorom_score, hirom_score) {
        return RomMapping::ExLoRom;
    }
    // S-DD1 header: LoROM-located, map mode $x2, coprocessor field 4 (cart
    // type $43/$45). Size alone misses 4 MiB images.
    let sdd1_header = data.len() > 0x7FD6 && data[0x7FD5] & 0x0F == 2 && data[0x7FD6] >> 4 == 4;
    if hirom_score > lorom_score {
        RomMapping::HiRom
    } else if data.len() > 0x400000 || sdd1_header {
        RomMapping::Sdd1ExLoRom
    } else {
        RomMapping::LoRom
    }
}

pub fn vector_table_offset(data: &[u8]) -> usize {
    match detect_rom_mapping(data) {
        RomMapping::LoRom | RomMapping::Sdd1ExLoRom | RomMapping::Sa1 => 0x7FE0,
        RomMapping::HiRom => 0xFFE0,
        RomMapping::ExHiRom => 0x40FFE0,
        RomMapping::ExLoRom => 0x407FE0,
    }
}

/// Load a ROM image, stripping a 512-byte copier header if present.
pub fn load_rom<P: AsRef<Path>>(path: P) -> io::Result<Vec<u8>> {
    let data = std::fs::read(path)?;
    if data.len() % 1024 == 512 {
        Ok(data[512..].to_vec())
    } else {
        Ok(data)
    }
}

/// LoROM (bank, addr) -> physical ROM byte offset. `addr` must be in
/// $8000-$FFFF (the Python asserts this).
#[inline]
pub fn lorom_offset(bank: u32, addr: u32) -> usize {
    // Always assert (Python uses a bare `assert`, active in all builds) so an
    // invalid address fails loudly instead of underflowing in release.
    assert!(
        (0x8000..=0xFFFF).contains(&addr),
        "addr ${addr:04X} not in LoROM range $8000-$FFFF"
    );
    ((bank & 0x7F) as usize) * 0x8000 + (addr as usize - 0x8000)
}

pub fn rom_offset(mapping: RomMapping, bank: u32, addr: u32) -> usize {
    let bank = bank & 0xFF;
    let addr = addr & 0xFFFF;
    assert!(
        bank != 0x7E && bank != 0x7F,
        "WRAM address has no ROM offset"
    );
    match mapping {
        RomMapping::Sa1 => {
            if bank >= 0xc0 {
                return (((bank - 0xc0) << 16) | addr) as usize;
            }
            assert!(
                (bank & 0x7f) < 0x40 && addr >= 0x8000,
                "not a SA-1 ROM window"
            );
            ((if bank & 0x80 != 0 { 0x200000 } else { 0 })
                | ((bank & 0x3f) << 15)
                | (addr & 0x7fff)) as usize
        }
        RomMapping::Sdd1ExLoRom if (0xC0..=0xFF).contains(&bank) => {
            let page = SDD1_MMC_DEFAULT_PAGES[((bank >> 4) & 3) as usize];
            let addr24 = ((bank as usize) << 16) | addr as usize;
            (page << 20) | (addr24 & 0xFFFFF)
        }
        RomMapping::ExLoRom => {
            assert!(
                (0x8000..=0xFFFF).contains(&addr),
                "addr ${addr:04X} not in ExLoROM range $8000-$FFFF"
            );
            // CPU address bit 23 is inverted into ROM offset bit 22.
            (if bank & 0x80 != 0 { 0 } else { 0x40_0000 })
                | (((bank & 0x7F) as usize) << 15)
                | (addr as usize & 0x7FFF)
        }
        RomMapping::Sdd1ExLoRom | RomMapping::LoRom => lorom_offset(bank, addr),
        RomMapping::HiRom => {
            let canonical_bank = bank & 0x7F;
            assert!(
                canonical_bank >= 0x40 || addr >= 0x8000,
                "address ${bank:02X}:{addr:04X} is not in a HiROM ROM window"
            );
            (((canonical_bank & 0x3F) as usize) << 16) | addr as usize
        }
        RomMapping::ExHiRom => {
            let canonical_bank = bank & 0x7F;
            assert!(
                canonical_bank >= 0x40 || addr >= 0x8000,
                "address ${bank:02X}:{addr:04X} is not in an ExHiROM ROM window"
            );
            // CPU address bit 23 is inverted into ROM offset bit 22.
            (if bank & 0x80 != 0 { 0 } else { 0x40_0000 })
                | (((bank & 0x3F) as usize) << 16)
                | addr as usize
        }
    }
}

pub fn is_rom_address(mapping: RomMapping, bank: u32, addr: u32) -> bool {
    let bank = bank & 0xFF;
    let addr = addr & 0xFFFF;
    if bank == 0x7E || bank == 0x7F {
        return false;
    }
    match mapping {
        RomMapping::Sa1 => bank >= 0xc0 || ((bank & 0x7f) < 0x40 && addr >= 0x8000),
        RomMapping::Sdd1ExLoRom if (0xC0..=0xFF).contains(&bank) => true,
        RomMapping::ExLoRom => addr >= 0x8000,
        RomMapping::Sdd1ExLoRom | RomMapping::LoRom => {
            addr >= 0x8000 && !(0x40..0x80).contains(&bank)
        }
        RomMapping::HiRom | RomMapping::ExHiRom => (bank & 0x7F) >= 0x40 || addr >= 0x8000,
    }
}

/// A RAM-executed-from-ROM region: the bytes at WRAM `ram_addr..ram_addr+length`
/// (in `ram_bank`) are a linear copy of ROM `rom_off..` (in `rom_bank`). All
/// logical addresses stay at the WRAM execution address; only byte-fetch is
/// redirected to the ROM source. Mirrors the Python 5-tuple
/// `(ram_bank, ram_addr, rom_bank, rom_off, length)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct RelocRegion {
    pub ram_bank: u8,
    pub ram_addr: u16,
    pub rom_bank: u8,
    pub rom_off: u16,
    pub length: u32,
    /// Some(off): the source bytes are at this byte offset of the (extended) ROM image, outside every ROM bank: how RAM images are
    /// placed (designs/core-capture.md G5; a 4 MiB LoROM has no bank left past its ROM). None: (rom_bank, rom_off) through the map.
    pub file_off: Option<u32>,
}

impl RelocRegion {
    pub fn new(ram_bank: u32, ram_addr: u32, rom_bank: u32, rom_off: u32, length: u32) -> Self {
        RelocRegion {
            ram_bank: (ram_bank & 0xFF) as u8,
            ram_addr: (ram_addr & 0xFFFF) as u16,
            rom_bank: (rom_bank & 0xFF) as u8,
            rom_off: (rom_off & 0xFFFF) as u16,
            length,
            file_off: None,
        }
    }
    /// A region whose bytes sit at `file_off` of the ROM image (appended past the ROM; no ROM bank names them).
    pub fn at_file_offset(ram_bank: u32, ram_addr: u32, file_off: u32, length: u32) -> Self {
        RelocRegion { file_off: Some(file_off), ..RelocRegion::new(ram_bank, ram_addr, 0, 0, length) }
    }
}

/// Return the matching reloc region for (bank, addr), or `None`. A match means
/// `addr` is in `[ram_addr, ram_addr+length)` for the given `ram_bank`.
pub fn addr_in_reloc_region(bank: u32, addr: u32, regions: &[RelocRegion]) -> Option<RelocRegion> {
    if regions.is_empty() {
        return None;
    }
    let bank = (bank & 0xFF) as u8;
    let addr = addr & 0xFFFF;
    for r in regions {
        if r.ram_bank != bank {
            continue;
        }
        let base = r.ram_addr as u32;
        if base <= addr && addr < base + r.length {
            return Some(*r);
        }
    }
    None
}

/// Map (bank, addr) to a physical ROM byte offset, reloc-aware. If (bank, addr)
/// is inside a registered reloc region, return the ROM offset of the source
/// byte; otherwise fall back to plain `lorom_offset`.
pub fn addr_to_rom_offset(
    mapping: RomMapping,
    bank: u32,
    addr: u32,
    regions: &[RelocRegion],
) -> usize {
    if let Some(r) = addr_in_reloc_region(bank, addr, regions) {
        let delta = (addr & 0xFFFF) - (r.ram_addr as u32);
        if let Some(off) = r.file_off {
            return off as usize + delta as usize;
        }
        return rom_offset(mapping, r.rom_bank as u32, r.rom_off as u32) + delta as usize;
    }
    rom_offset(mapping, bank, addr)
}

/// Borrow a `length`-byte slice of the ROM at LoROM (bank, addr).
pub fn rom_slice(rom: &[u8], bank: u32, addr: u32, length: usize) -> &[u8] {
    let off = lorom_offset(bank, addr);
    let end = (off + length).min(rom.len());
    &rom[off.min(rom.len())..end]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lorom_basic() {
        // bank 0, $8000 -> offset 0
        assert_eq!(lorom_offset(0x00, 0x8000), 0);
        // bank 1, $8000 -> 0x8000
        assert_eq!(lorom_offset(0x01, 0x8000), 0x8000);
        // bank&0x7F masks high bit
        assert_eq!(lorom_offset(0x80, 0x8000), 0);
        // addr offset within bank
        assert_eq!(lorom_offset(0x00, 0xD127), 0xD127 - 0x8000);
    }

    #[test]
    fn reloc_redirect() {
        // Star Fox: $7E:321F <- ROM $02:8000, len 0x5C00-ish.
        let regions = vec![RelocRegion::new(0x7E, 0x321F, 0x02, 0x8000, 0x6000)];
        // Inside the region: $7E:321F maps to ROM offset of $02:8000.
        assert_eq!(
            addr_to_rom_offset(RomMapping::LoRom, 0x7E, 0x321F, &regions),
            lorom_offset(0x02, 0x8000)
        );
        // Offset 0x10 in: maps 0x10 past the ROM base.
        assert_eq!(
            addr_to_rom_offset(RomMapping::LoRom, 0x7E, 0x322F, &regions),
            lorom_offset(0x02, 0x8000) + 0x10
        );
        // Outside the region (different bank) falls back to lorom_offset.
        assert!(addr_in_reloc_region(0x00, 0x8000, &regions).is_none());
    }

    #[test]
    fn reloc_at_file_offset() {
        // a RAM image appended past a 4 MiB LoROM: its bytes are named by file offset, not by a ROM bank
        let regions = vec![RelocRegion::at_file_offset(0x00, 0x0100, 0x40_0010, 6)];
        assert_eq!(addr_to_rom_offset(RomMapping::LoRom, 0x00, 0x0103, &regions), 0x40_0013);
        assert_eq!(addr_to_rom_offset(RomMapping::HiRom, 0x00, 0x0100, &regions), 0x40_0010);
        assert!(addr_in_reloc_region(0x7E, 0x0100, &regions).is_none());
    }

    #[test]
    fn mapping_detection_and_hirom_offsets() {
        let mut rom = vec![0u8; 0x10000];
        rom[0xFFD5] = 0x21;
        rom[0xFFFC..0xFFFE].copy_from_slice(&0x84F8u16.to_le_bytes());
        rom[0xFFDC..0xFFDE].copy_from_slice(&0x1234u16.to_le_bytes());
        rom[0xFFDE..0xFFE0].copy_from_slice(&0xEDCBu16.to_le_bytes());
        assert_eq!(detect_rom_mapping(&rom), RomMapping::HiRom);
        assert_eq!(vector_table_offset(&rom), 0xFFE0);
        assert_eq!(rom_offset(RomMapping::HiRom, 0x80, 0x84F8), 0x84F8);
        assert_eq!(rom_offset(RomMapping::HiRom, 0xC0, 0x1234), 0x1234);
        assert_eq!(rom_offset(RomMapping::HiRom, 0xFD, 0x819D), 0x3D819D);
    }

    #[test]
    fn detects_and_maps_sdd1_exlorom_windows() {
        let mut rom = vec![0u8; 0x600000];
        rom[0x7FD5] = 0x32;
        rom[0x7FFC..0x7FFE].copy_from_slice(&0xFEC1u16.to_le_bytes());
        rom[0x7FDC..0x7FDE].copy_from_slice(&0xEC47u16.to_le_bytes());
        rom[0x7FDE..0x7FE0].copy_from_slice(&0x13B8u16.to_le_bytes());
        assert_eq!(detect_rom_mapping(&rom), RomMapping::Sdd1ExLoRom);
        assert_eq!(vector_table_offset(&rom), 0x7FE0);
        assert!(is_rom_address(RomMapping::Sdd1ExLoRom, 0xC0, 0x0000));
        assert!(is_rom_address(RomMapping::Sdd1ExLoRom, 0xFF, 0xFFFF));
        assert_eq!(rom_offset(RomMapping::Sdd1ExLoRom, 0xC0, 0x0000), 0);
        assert_eq!(rom_offset(RomMapping::Sdd1ExLoRom, 0xD0, 0x0000), 0x100000);
        assert_eq!(rom_offset(RomMapping::Sdd1ExLoRom, 0xFF, 0xFFFF), 0x3FFFFF);
        assert_eq!(rom_offset(RomMapping::Sdd1ExLoRom, 0x80, 0x8000), 0);
    }

    #[test]
    fn detects_sdd1_in_a_four_mib_image_by_header() {
        let rom = header_image(0x400000, 0x7FC0, 0x32, 0x43);
        assert_eq!(detect_rom_mapping(&rom), RomMapping::Sdd1ExLoRom);
        assert_eq!(rom_offset(RomMapping::Sdd1ExLoRom, 0xC0, 0x8089), 0x8089);
        let plain = header_image(0x400000, 0x7FC0, 0x20, 0x00);
        assert_eq!(detect_rom_mapping(&plain), RomMapping::LoRom);
    }

    fn exhirom_image(size: usize, map_mode: u8) -> Vec<u8> {
        let mut rom = vec![0xFFu8; size];
        let header = 0x40FFC0;
        rom[header + 0x15] = map_mode;
        rom[header + 0x1C..header + 0x20].copy_from_slice(&[0xCB, 0xED, 0x34, 0x12]);
        rom[header + 0x3C..header + 0x3E].copy_from_slice(&[0x00, 0x80]);
        rom
    }

    #[test]
    fn exhirom_detection_and_vector_table() {
        let rom = exhirom_image(0x600000, 0x25);
        assert_eq!(detect_rom_mapping(&rom), RomMapping::ExHiRom);
        assert_eq!(vector_table_offset(&rom), 0x40FFE0);
        // Fast ROM variant of the map mode.
        assert_eq!(
            detect_rom_mapping(&exhirom_image(0x600000, 0x35)),
            RomMapping::ExHiRom
        );
        // A different map mode at the third location is not a candidate.
        assert_ne!(
            detect_rom_mapping(&exhirom_image(0x600000, 0x21)),
            RomMapping::ExHiRom
        );
        // Too short to hold the third header.
        let mut short = exhirom_image(0x410000, 0x25);
        short.truncate(0x410000 - 0x10);
        assert_ne!(detect_rom_mapping(&short), RomMapping::ExHiRom);
    }

    #[test]
    fn exhirom_offsets_follow_address_bit_23() {
        let m = RomMapping::ExHiRom;
        // Banks with CPU bit 23 set reach the first half.
        assert_eq!(rom_offset(m, 0xC0, 0x0000), 0x000000);
        assert_eq!(rom_offset(m, 0xC1, 0x1234), 0x011234);
        assert_eq!(rom_offset(m, 0x80, 0x8000), 0x008000);
        assert_eq!(rom_offset(m, 0xFF, 0xFFFF), 0x3FFFFF);
        // Banks with it clear reach the second half.
        assert_eq!(rom_offset(m, 0x40, 0x0000), 0x400000);
        assert_eq!(rom_offset(m, 0x7D, 0xFFFF), 0x7DFFFF);
        assert_eq!(rom_offset(m, 0x00, 0x8000), 0x408000);
        assert_eq!(rom_offset(m, 0x00, 0xFFC0), 0x40FFC0);
        assert_eq!(rom_offset(m, 0x3F, 0xFFFF), 0x7FFFFF);
        assert!(is_rom_address(m, 0xC1, 0x1234));
        assert!(is_rom_address(m, 0x40, 0x1234));
        assert!(!is_rom_address(m, 0x01, 0x1234));
        assert!(!is_rom_address(m, 0x7E, 0x8000));
        assert!(!is_rom_address(m, 0x7F, 0xFFFF));
    }

    #[test]
    fn exhirom_aliases_stay_within_one_half() {
        let m = RomMapping::ExHiRom;
        assert_eq!(rom_bank_aliases(m, 0x00, 0x9000), [0x00, 0x40]);
        assert_eq!(rom_bank_aliases(m, 0x80, 0x9000), [0x80, 0xC0]);
        assert_eq!(rom_bank_aliases(m, 0xC0, 0x1000), [0xC0]);
        assert_eq!(rom_bank_aliases(m, 0x40, 0x1000), [0x40]);
        assert!(rom_bank_aliases(m, 0x00, 0x1000).is_empty());
        assert!(rom_bank_aliases(m, 0x7E, 0x9000).is_empty());
        // XOR $80 is not an execution mirror: the bytes differ.
        assert_eq!(execution_mirror_bank(m, 0x00), None);
        assert_eq!(execution_mirror_bank(m, 0x80), None);
        assert_eq!(execution_mirror_bank(m, 0xC0), None);
    }

    fn header_image(size: usize, at: usize, map_mode: u8, chipset: u8) -> Vec<u8> {
        let mut rom = vec![0xFFu8; size];
        put_header(&mut rom, at, map_mode, chipset);
        rom
    }

    fn put_header(rom: &mut [u8], at: usize, map_mode: u8, chipset: u8) {
        rom[at + 0x15] = map_mode;
        rom[at + 0x16] = chipset;
        rom[at + 0x1C..at + 0x20].copy_from_slice(&[0xCB, 0xED, 0x34, 0x12]);
        rom[at + 0x3C..at + 0x3E].copy_from_slice(&[0x00, 0x80]);
    }

    #[test]
    fn exlorom_detection_and_vector_table() {
        for mode in [0x20, 0x30, 0x22] {
            let rom = header_image(0x600000, 0x407FC0, mode, 0x02);
            assert_eq!(detect_rom_mapping(&rom), RomMapping::ExLoRom);
            assert_eq!(vector_table_offset(&rom), 0x407FE0);
        }
        let mut both = header_image(0x600000, 0x7FC0, 0x20, 0x02);
        put_header(&mut both, 0x407FC0, 0x20, 0x02);
        assert_eq!(detect_rom_mapping(&both), RomMapping::ExLoRom);
    }

    #[test]
    fn exlorom_is_not_confused_with_sdd1_or_other_layouts() {
        let sdd1 = header_image(0x600000, 0x7FC0, 0x22, 0x45);
        assert_eq!(detect_rom_mapping(&sdd1), RomMapping::Sdd1ExLoRom);
        let mut both = sdd1.clone();
        put_header(&mut both, 0x407FC0, 0x20, 0x02);
        assert_eq!(detect_rom_mapping(&both), RomMapping::Sdd1ExLoRom);
        let mut other = header_image(0x600000, 0x7FC0, 0x20, 0x02);
        put_header(&mut other, 0x407FC0, 0x22, 0x45);
        assert_ne!(detect_rom_mapping(&other), RomMapping::ExLoRom);
        assert_ne!(
            detect_rom_mapping(&header_image(0x600000, 0x407FC0, 0x21, 0x02)),
            RomMapping::ExLoRom
        );
        let mut short = header_image(0x408000, 0x407FC0, 0x20, 0x02);
        short.truncate(0x408000 - 0x10);
        assert_ne!(detect_rom_mapping(&short), RomMapping::ExLoRom);
        assert_eq!(
            detect_rom_mapping(&header_image(0x400000, 0x7FC0, 0x20, 0x02)),
            RomMapping::LoRom
        );
        assert_eq!(
            detect_rom_mapping(&header_image(0x600000, 0x40FFC0, 0x25, 0x02)),
            RomMapping::ExHiRom
        );
    }

    #[test]
    fn exlorom_offsets_follow_address_bit_23() {
        let m = RomMapping::ExLoRom;
        assert_eq!(rom_offset(m, 0x80, 0x8000), 0x000000);
        assert_eq!(rom_offset(m, 0x81, 0x8000), 0x008000);
        assert_eq!(rom_offset(m, 0xFF, 0xFFFF), 0x3FFFFF);
        assert_eq!(rom_offset(m, 0x00, 0x8000), 0x400000);
        assert_eq!(rom_offset(m, 0x01, 0x8000), 0x408000);
        assert_eq!(rom_offset(m, 0x00, 0xFFC0), 0x407FC0);
        assert_eq!(rom_offset(m, 0x7D, 0xFFFF), 0x400000 + 0x7D * 0x8000 + 0x7FFF);
        assert!(is_rom_address(m, 0x00, 0x8000));
        assert!(is_rom_address(m, 0x70, 0x8000));
        assert!(!is_rom_address(m, 0x00, 0x7FFF));
        assert!(!is_rom_address(m, 0x7E, 0x8000));
        assert!(!is_rom_address(m, 0x7F, 0xFFFF));
        // Banks differing in bit 7 reach different bytes: no mirror, no alias.
        for bank in [0x00, 0x3F, 0x80, 0xC0, 0xFF] {
            assert_eq!(execution_mirror_bank(m, bank), None);
        }
        assert!(rom_bank_aliases(m, 0x00, 0x9000).is_empty());
    }
}
