/* cx4_behavior_bsnes.inc: the Cx4's bsnes behavior (spec 6.2i), today's code moved out of cx4.c unchanged. The base variant: a function guarded by
 * CX4_OVERRIDE_<name> is replaced by a variant that defines the macro before including this file (cx4_behavior_mesence.inc does); every other
 * function is inherited from here. CX4_V(name) names the function for the variant being compiled. */

#ifndef CX4_OVERRIDE_dma
/* DMA ($7F47 start): the whole transfer in one call; same-space transfers (ROM->ROM, RAM->RAM) wedge the bus. */
static void CX4_V(dma)(Cx4 *c) {
  cx4_evlog(c, "dma_begin src=%06X dst=%06X len=%u", c->io.dma.source,
            c->io.dma.target, (unsigned)c->io.dma.length);
  for (uint32_t offset = 0; offset < c->io.dma.length; offset++) {
    const uint32_t source = (c->io.dma.source + offset) & M24;
    const uint32_t target = (c->io.dma.target + offset) & M24;
    /* Same-space transfers wedge the bus on hardware; reproduce that. */
    if (cx4_is_rom(c, source) && cx4_is_rom(c, target)) { cx4_lock(c); return; }
    if (cx4_is_ram(c, source) && cx4_is_ram(c, target)) { cx4_lock(c); return; }
    /* fpga: a byte whose destination is the data RAM reads its source one
     * cycle faster (the MiSTer core's DMA_WAIT_CNT = WS1 - 1 case). */
    uint32_t src_wait = cx4_wait(c, source);
    if (c->fpga) {
      uint32_t lin;
      if (addr_dram(c, target, &lin) && src_wait > 1) src_wait--;
    }
    cx4_step(c, src_wait);
    const uint8_t data = cx4_bus_read(c, source);
    cx4_step(c, cx4_wait(c, target));
    cx4_bus_write(c, target, data);
  }
  c->io.dma.enable = 0;
  c->fill_end = c->consumed;
  cx4_evlog(c, "dma_end");
}
#endif

#ifndef CX4_OVERRIDE_ld_p
/* LD P,Rn takes a 4-bit GPR index and truncates to the 15-bit P. */
static void CX4_V(ld_p)(Cx4 *c, uint16_t opcode) {
  c->r.p = (uint16_t)(c->r.gpr[opcode & M4] & M15);
}
#endif
