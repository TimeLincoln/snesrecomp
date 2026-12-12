/* cx4_behavior_mesence.inc: the Cx4's MesenCE behavior (spec 6.2i), overriding only what differs from the bsnes variant (inherited by including it last).
 * Source: MesenCE Core/SNES/Coprocessors/CX4/Cx4.cpp and Cx4.Instructions.cpp (behavior only). */
#define CX4_OVERRIDE_dma 1
#define CX4_OVERRIDE_ld_p 1

/* The handler type of an address in MesenCE's Cx4 mapping (Cx4.cpp:19-43): 1 cartridge ROM, 2 save RAM, 3 the Cx4's own handler (data RAM and registers), 0 none. */
static unsigned CX4_V(handler_type)(const Cx4 *c, uint32_t address) {
  uint32_t lin;
  if (addr_rom(c, address, &lin)) return 1;
  if (addr_ram(c, address, &lin)) return 2;
  if (addr_dram(c, address, &lin) || addr_io(c, address, &lin)) return 3;
  return 0;
}

/* LD P,src (Cx4.Instructions.cpp:367-375, Load case 3): P = GetSourceValue(src) & 0x7FFF, like the other Load destinations, so sources $2E/$2F start a bus read. */
static void CX4_V(ld_p)(Cx4 *c, uint16_t opcode) {
  c->r.p = (uint16_t)(cx4_read_register(c, (uint8_t)(opcode & M7)) & M15);
}

/* DMA (Cx4.cpp:216-249 ProcessDma): one byte per call, because the run loop tests the target cycle after every byte (240-242); the position is kept in
 * dma_pos (MesenCE Dma.Pos). A transfer whose source or destination has no handler, whose two handler types are equal, or whose destination is ROM wedges the bus
 * (225-232): locked, position cleared, DMA disabled. */
static void CX4_V(dma)(Cx4 *c) {
  if (c->dma_pos == 0)
    cx4_evlog(c, "dma_begin src=%06X dst=%06X len=%u", c->io.dma.source, c->io.dma.target, (unsigned)c->io.dma.length);
  if (c->dma_pos < c->io.dma.length) {
    const uint32_t source = (c->io.dma.source + c->dma_pos) & M24;
    const uint32_t target = (c->io.dma.target + c->dma_pos) & M24;
    const unsigned st = CX4_V(handler_type)(c, source), dt = CX4_V(handler_type)(c, target);
    if (!st || !dt || st == dt || dt == 1) { cx4_lock(c); c->dma_pos = 0; c->io.dma.enable = 0; return; }
    cx4_step(c, CX4_K_DMA_SRC, cx4_wait(c, CX4_K_DMA_SRC, source));
    const uint8_t data = cx4_bus_read(c, source);
    cx4_step(c, CX4_K_DMA_DST, cx4_wait(c, CX4_K_DMA_DST, target));
    cx4_bus_write(c, target, data);
    c->dma_pos++;
  }
  if (c->dma_pos >= c->io.dma.length) {
    c->dma_pos = 0;
    c->io.dma.enable = 0;
    c->fill_end = c->consumed;
    cx4_evlog(c, "dma_end");
  }
}

/* The position is guest-visible while a transfer is cut: saved after the leaf's stream (the bsnes stream is unchanged). */
static void CX4_V(saveload_extra)(Cx4 *c, struct SaveLoadInfo *sli) { sli->func(sli, &c->dma_pos, sizeof c->dma_pos); }

#include "cx4_behavior_bsnes.inc"
