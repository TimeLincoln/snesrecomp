/* The mesence timing model (experimental; referee: MesenCE): a FULL execution model built from MesenCE's source (nesdev-org/MesenCE 7756516, Core/SNES/, behavior
 * only, nothing copied), user decision 2026-12-08. Every rule below carries its MesenCE file:line; every difference from the bsnes model is labeled behavior (what
 * accesses happen) or timing (how long, where events land) per spec 6.2a, and listed in designs/facts/mesence-conformance.md.
 * The S-CPU side is here (bus rows, cut rules, 65816 overrides); the DMA/HDMA/refresh, PPU counter and joypad rows are in shapes/scpu_*.c under SHAPE_REF_MESENCE. */
/* included by shape_models_builtin.c (so every link that has the registry has the model) */

/* S-CPU bus timing. Evidence: SnesMemoryManager.cpp:88-127 GenerateMasterClockTable, :413-416 GetCpuSpeed (index = MEMSEL << 10 | bank bits 7:6 << 8 | page), :423-449
 * (speeds 6, 8, 12); SnesCpu.cpp:88-96 Idle() = SetCpuSpeed(6). Rows in decode order. Same map as bsnes (cpu-memory.cpp:9-37): no difference (tests/shapes/mesence_bus_test.c). */
static const ShapeBusRule k_mesence_bus[] = {
  { 0x40, 0x7f, 0x0000, 0xffff, 8, 8 },      /* :92-95 banks $40-$7F (HiROM image, WRAM; FX3 ROM banks $40-$6F and FX RAM $70-$71): slow */
  { 0xc0, 0xff, 0x0000, 0xffff, 8, 6 },      /* :96-99 banks $C0-$FF: slow or fast by MEMSEL */
  { 0x00, 0x3f, 0x8000, 0xffff, 8, 8 },      /* :117-119 pages $80+ of banks $00-$3F: slow */
  { 0x80, 0xbf, 0x8000, 0xffff, 8, 6 },      /* :120-124 pages $80+ of banks $80-$BF: by MEMSEL */
  { 0x00, 0xbf, 0x0000, 0x1fff, 8, 8 },      /* :102-104 */
  { 0x00, 0xbf, 0x2000, 0x3fff, 6, 6 },      /* :105-107 */
  { 0x00, 0xbf, 0x4000, 0x41ff, 12, 12 },    /* :108-110 manual joypad: extra slow */
  { 0x00, 0xbf, 0x4200, 0x5fff, 6, 6 },      /* :111-113 */
  { 0x00, 0xbf, 0x6000, 0x7fff, 8, 8 },      /* :114-116 (the FX3 registers $7000-$7FFF live here: Gsu.cpp:56-57) */
};

static ShapeModel k_mesence = { "mesence", k_mesence_bus, sizeof k_mesence_bus / sizeof k_mesence_bus[0], 6, NULL, 0,
                         "experimental; referee: MesenCE (nesdev-org/MesenCE 7756516, Core/SNES/, behavior only, never copied). Built from MesenCE's source, not verified against hardware, "
                         "bsnes or the fpga core; every difference from bsnes is a behavior override or timing data, listed in facts/mesence-conformance.md",
                         0, SHM_F_EXPERIMENTAL, "MesenCE", NULL, 0 };
