/* The GSU core, compiled twice from superfx.c: once per timing reference with SFX_FPGA a
 * constant (0: bsnes, 1: fpga), so the default mode pays nothing for the fpga rules and
 * the fpga mode nothing for tests of the mode. Not a header: include only from superfx.c,
 * which renames the functions per variant around each include. */


static void step_clocks(SuperFx *f, unsigned kind, unsigned clocks) {
  SFX_PROBE_STEP(f, clocks);
  if (f->romcl) {
    unsigned n = clocks < f->romcl ? clocks : f->romcl;
    f->romcl -= n;
    if (!f->romcl) {
      f->sfr &= (uint16_t)~SFR_R;
      f->romdr = gsu_read(f, ((uint32_t)f->rombr << 16) | rv(f, 14));
    }
  }
  if (f->ramcl) {
    unsigned n = clocks < f->ramcl ? clocks : f->ramcl;
    f->ramcl -= n;
    if (!f->ramcl && !SFX_FPGA)   /* fpga: the bytes were applied at issue */
      gsu_write(f, 0x700000u + ((uint32_t)f->rambr << 16) + f->ramar,
                f->ramdr);
  }
#if !SFX_FPGA
  /* bsnes SuperFX::step yields to the S-CPU after every step: an instruction running on a credit that can run out stops here when it is spent */
  if (f->flight.armed) { sfx_armed_step(f, kind, clocks); return; }
#endif
  sfx_debit(f, kind, clocks);
}

static void sync_rom(SuperFx *f) { if (f->romcl) step_clocks(f, SFX_K_WAIT, f->romcl); }
static uint8_t read_rom_buffer(SuperFx *f) { sync_rom(f); return f->romdr; }
static void update_rom_buffer(SuperFx *f) {
  f->sfr |= SFR_R;
  /* fpga: the MiSTer core's ROM buffer answers 12 (8 fast) clocks after the
   * instruction that changed R14 (docs/TIMING_REFERENCE.md). */
  f->romcl = SFX_L(f, SFX_K_ROM_LATENCY, SFX_FPGA ? (f->clsr ? 8 : 12) : (f->clsr ? 5 : 6));
}
static void sync_ram(SuperFx *f) { if (f->ramcl) step_clocks(f, SFX_K_WAIT, f->ramcl); }
static uint8_t read_ram_buffer(SuperFx *f, uint16_t a) {
  sync_ram(f);
  return gsu_read(f, 0x700000u + ((uint32_t)f->rambr << 16) + a);
}
static void write_ram_buffer(SuperFx *f, uint16_t a, uint8_t v) {
  sync_ram(f);
  if (SFX_FPGA) {
    /* The store retires one clock-enable after its access starts (when the
     * previous access has ended); the RAM unit stays busy for the rest of it:
     * a word is two accesses, a byte one access plus a clock-enable (STB adds
     * it). The next RAM-class operation (or STOP) waits for the unit. The byte
     * lands at issue: the S-CPU cannot see GSU RAM while it runs. */
    const unsigned ce = SFX_L(f, SFX_K_RAM_CE, f->clsr ? 1 : 2);
    step_clocks(f, SFX_K_RAM_CE, ce);
    f->ramcl = SFX_L(f, SFX_K_RAM_ACCESS, f->clsr ? 5 : 6) - ce;
    gsu_write(f, 0x700000u + ((uint32_t)f->rambr << 16) + a, v);
    return;
  }
  f->ramcl = SFX_L(f, SFX_K_RAM_ACCESS, f->clsr ? 5 : 6);
  f->ramar = a;
  f->ramdr = v;
}
/* The high byte of a word store: queued behind the low byte's access. */
static void write_ram_buffer_next(SuperFx *f, uint16_t a, uint8_t v) {
  if (!SFX_FPGA) { write_ram_buffer(f, a, v); return; }
  gsu_write(f, 0x700000u + ((uint32_t)f->rambr << 16) + a, v);
  f->ramcl += SFX_L(f, SFX_K_RAM_ACCESS, f->clsr ? 5 : 6);
}
/* A multiplier's extra cycles: under fpga they run alongside the owed cache-line fill overhead. */
static void mult_clocks(SuperFx *f, unsigned n) {
  if (SFX_FPGA) {
    const unsigned a = n < f->fill_owed ? n : f->fill_owed;
    f->fill_owed -= a; n -= a;
  }
  if (n) step_clocks(f, SFX_K_MULT, n);
}
/* fpga: a RAM load stalls the GSU for the access (a word takes two accesses;
 * a byte one access plus one clock-enable). */
static void ram_load_stall(SuperFx *f, unsigned bytes) {
  if (!SFX_FPGA) return;
  const unsigned t = SFX_L(f, SFX_K_RAM_ACCESS, f->clsr ? 5 : 6);
  step_clocks(f, SFX_K_RAM_ACCESS, bytes == 2 ? 2 * t : t + SFX_L(f, SFX_K_RAM_CE_LOAD, f->clsr ? 1 : 2));
}

static uint8_t read_opcode(SuperFx *f, uint16_t a) {
  uint16_t off = (uint16_t)(a - f->cbr);
  if (off < 512) {
    if (!f->cache_valid[off >> 4]) {
      uint16_t dp = off & 0xfff0;
      uint32_t sp = ((uint32_t)f->pbr << 16) | ((f->cbr + dp) & 0xfff0);
      sfx_cache_touch(f);
      for (unsigned n = 0; n < 16; n++) {
        step_clocks(f, SFX_K_FILL_BYTE, SFX_L(f, SFX_K_FILL_BYTE, f->clsr ? 5 : 6));
        f->cache[dp++] = gsu_read(f, sp++);
      }
      if (SFX_FPGA) {
        /* line-fill overhead after the last byte; the extra cycles of the
         * instruction being fetched for (MULT) run alongside it */
        { const unsigned tail = SFX_L(f, SFX_K_FILL_TAIL, f->clsr ? 2 : 4);
          step_clocks(f, SFX_K_FILL_TAIL, tail);
          f->fill_owed += tail; }
      }
      f->cache_valid[off >> 4] = true;
    } else step_clocks(f, SFX_K_HIT, SFX_L(f, SFX_K_HIT, f->clsr ? 1 : 2));
    return f->cache[off];
  }
  if (f->pbr <= 0x5f) {
    if (SFX_FPGA && f->romcl) {
      /* the fetch starts one clock-enable before the buffer load ends */
      sync_rom(f);
      step_clocks(f, SFX_K_FETCH_BUSY, SFX_L(f, SFX_K_FETCH_BUSY, f->clsr ? 4 : 4));
      return gsu_read(f, ((uint32_t)f->pbr << 16) | a);
    }
    sync_rom(f);
    step_clocks(f, SFX_K_FETCH_ROM, SFX_L(f, SFX_K_FETCH_ROM, f->clsr ? 5 : 6));
    return gsu_read(f, ((uint32_t)f->pbr << 16) | a);
  }
  sync_ram(f);
  step_clocks(f, SFX_K_FETCH_RAM, SFX_L(f, SFX_K_FETCH_RAM, f->clsr ? 5 : 6));
  return gsu_read(f, ((uint32_t)f->pbr << 16) | a);
}

static uint8_t pipe(SuperFx *f) {
  uint8_t out = f->pipeline;
  wr(f, 15, rv(f, 15) + 1);
  f->pipeline_pc = ((uint32_t)f->pbr << 16) | rv(f, 15);
  f->pipeline = read_opcode(f, rv(f, 15));
  f->r[15].modified = false;
  return out;
}

/* An address operand of SM/LM/SMS/LMS: under fpga the RAM unit's busy time does not run while it is fetched. */
#if defined(__GNUC__)
__attribute__((always_inline))
#endif
static inline uint8_t pipe_ram_operand(SuperFx *f) {
  if (!SFX_FPGA || !f->ramcl) return pipe(f);
  const uint32_t busy = f->ramcl;
  const uint8_t v = pipe(f);
  f->ramcl = busy;
  return v;
}
static void flush_pixel(SuperFx *f, SuperFxPixelCache *p) {
  if (!p->bitpend) return;
  if (SFX_FPGA) sync_ram(f);   /* the previous background access finishes first */
  unsigned accesses = 0;
  uint8_t x0 = (uint8_t)(p->offset << 3), y = (uint8_t)(p->offset >> 5);
  uint32_t a = pixel_address(f, x0, y);
  for (unsigned n = 0; n < bpp(f); n++) {
    uint32_t by = ((n >> 1) << 4) + (n & 1);
    uint8_t d = 0;
    for (unsigned x = 0; x < 8; x++) d |= ((p->data[x] >> n) & 1) << x;
    if (p->bitpend != 0xff) {
      if (SFX_FPGA) accesses++; else step_clocks(f, SFX_K_PLANE, SFX_L(f, SFX_K_PLANE, f->clsr ? 5 : 6));
      d = (d & p->bitpend) | (gsu_read(f, a + by) & (uint8_t)~p->bitpend);
    }
    if (SFX_FPGA) accesses++; else step_clocks(f, SFX_K_PLANE, SFX_L(f, SFX_K_PLANE, f->clsr ? 5 : 6));
    gsu_write(f, a + by, d);
  }
  /* fpga: the flush runs in the background on the RAM unit. */
  if (SFX_FPGA) f->ramcl = accesses * SFX_L(f, SFX_K_RAM_ACCESS, f->clsr ? 5 : 6);
  p->bitpend = 0;
}

static void plot_native(SuperFx *f, uint8_t x, uint8_t y, uint8_t c) {
  uint16_t off = (uint16_t)((y << 5) + (x >> 3));
  if (off != f->pixel[0].offset) {
    flush_pixel(f, &f->pixel[1]);
    f->pixel[1] = f->pixel[0];
    f->pixel[0].bitpend = 0;
    f->pixel[0].offset = off;
  }
  x = (x & 7) ^ 7;
  f->pixel[0].data[x] = c;
  f->pixel[0].bitpend |= 1u << x;
  if (f->pixel[0].bitpend == 0xff) {
    flush_pixel(f, &f->pixel[1]);
    f->pixel[1] = f->pixel[0];
    f->pixel[0].bitpend = 0;
  }
}

static void plot(SuperFx *f, uint8_t x, uint8_t y) {
  if (plot_transparent(f)) return;
  plot_native(f, x, y, plot_color(f, x, y));
}

static uint8_t rpix(SuperFx *f, uint8_t x, uint8_t y) {
  flush_pixel(f, &f->pixel[1]); flush_pixel(f, &f->pixel[0]);
  if (SFX_FPGA) sync_ram(f);
  uint32_t a = pixel_address(f, x, y);
  uint8_t d = 0; x = (x & 7) ^ 7;
  for (unsigned n = 0; n < bpp(f); n++) {
    uint32_t by = ((n >> 1) << 4) + (n & 1);
    step_clocks(f, SFX_K_PLANE, SFX_L(f, SFX_K_PLANE, f->clsr ? 5 : 6));
    d |= ((gsu_read(f, a + by) >> x) & 1) << n;
  }
  if (SFX_FPGA) step_clocks(f, SFX_K_RPIX_TAIL, SFX_L(f, SFX_K_RPIX_TAIL, f->clsr ? 2 : 4));
  return d;
}

static void instruction(SuperFx *f, uint8_t op) {
  unsigned n = op & 15, a = alt(f);
  if (op == 0x00) {
    if (SFX_FPGA) sync_ram(f);   /* STOP waits for the RAM unit */
    if (f->presentation && f->presentation->active) {
      f->presentation->active = false;
      f->presentation->pending = true;
      f->replay_due = 1;
    }
    if (f->ws_render_active) {
      f->ws_render_active = false;
      if (f->enhancement_mode ==
          kSuperFxEnhancement_WidescreenLinearProjection) {
        f->ws_replay_pending = true;
        f->replay_due = 1;
      }
    }
    if (!(f->cfgr & 0x80)) { f->sfr |= SFR_IRQ; f->irq_pending = true; if (f->link) announce_publish_level(f->link, ANN_DEV_SFX, ANN_IRQ, 1u, superfx_now(f)); }
    job_stop(f);
    f->sfr &= (uint16_t)~SFR_G; f->pipeline = 1; f->pipeline_pc = UINT32_MAX;
    reset_prefix(f); return;
  }
  if (op == 0x01) { reset_prefix(f); return; }
  if (op == 0x02) {
    uint16_t c = rv(f,15) & 0xfff0; if (f->cbr != c) { f->cbr=c; flush_cache(f); }
    reset_prefix(f); return;
  }
  if (op == 0x03) { flag(f,SFR_CY,sr(f)&1); wd(f,sr(f)>>1); set_sz(f,rv(f,f->dreg)); reset_prefix(f); return; }
  if (op == 0x04) { bool c=sr(f)&0x8000; wd(f,(sr(f)<<1)|bit(f->sfr,2)); set_sz(f,rv(f,f->dreg)); flag(f,SFR_CY,c); reset_prefix(f); return; }
  if (op >= 0x05 && op <= 0x0f) {
    bool take = op==5 || (op==6 && bit(f->sfr,3)==bit(f->sfr,4)) ||
      (op==7 && bit(f->sfr,3)!=bit(f->sfr,4)) || (op==8 && !bit(f->sfr,1)) ||
      (op==9 && bit(f->sfr,1)) || (op==0x0a && !bit(f->sfr,3)) ||
      (op==0x0b && bit(f->sfr,3)) || (op==0x0c && !bit(f->sfr,2)) ||
      (op==0x0d && bit(f->sfr,2)) || (op==0x0e && !bit(f->sfr,4)) ||
      (op==0x0f && bit(f->sfr,4));
    int8_t d=(int8_t)pipe(f); if(take) wr(f,15,rv(f,15)+d); return;
  }
  if (op >= 0x10 && op <= 0x1f) { if (!(f->sfr&SFR_B)) f->dreg=n; else { wr(f,n,sr(f)); reset_prefix(f); } return; }
  if (op >= 0x20 && op <= 0x2f) { f->sreg=f->dreg=n; f->sfr|=SFR_B; return; }
  if (op >= 0x30 && op <= 0x3b) { f->ramaddr=rv(f,n); write_ram_buffer(f,f->ramaddr,(uint8_t)sr(f)); if(!(f->sfr&SFR_ALT1)) write_ram_buffer_next(f,f->ramaddr^1,(uint8_t)(sr(f)>>8)); else if(SFX_FPGA) f->ramcl+=SFX_L(f,SFX_K_RAM_CE_LOAD,f->clsr?1:2); reset_prefix(f); return; }
  if (op == 0x3c) { wr(f,12,rv(f,12)-1); set_sz(f,rv(f,12)); if(!bit(f->sfr,1)) wr(f,15,rv(f,13)); reset_prefix(f); return; }
  if (op == 0x3d) { f->sfr=(f->sfr&~SFR_B)|SFR_ALT1; return; }
  if (op == 0x3e) { f->sfr=(f->sfr&~SFR_B)|SFR_ALT2; return; }
  if (op == 0x3f) { f->sfr=(f->sfr&~SFR_B)|SFR_ALT1|SFR_ALT2; return; }
  if (op >= 0x40 && op <= 0x4b) { f->ramaddr=rv(f,n); uint16_t v=read_ram_buffer(f,f->ramaddr); if(!(f->sfr&SFR_ALT1)) v|=(uint16_t)read_ram_buffer(f,f->ramaddr^1)<<8; ram_load_stall(f,(f->sfr&SFR_ALT1)?1:2); wd(f,v); reset_prefix(f); return; }
  if (op == 0x4c) {
    const bool enhanced_replay =
        f->ws_replay_mode &&
        f->enhancement_mode ==
            kSuperFxEnhancement_WidescreenLinearProjection;
    if (!(f->sfr & SFR_ALT1)) {
      if (enhanced_replay)
        enhanced_plot(f, rv(f, 1), (uint8_t)rv(f, 2));
      else
        plot(f, (uint8_t)rv(f, 1), (uint8_t)rv(f, 2));
      wr(f, 1, rv(f, 1) + 1);
    } else {
      const uint8_t pixel =
          enhanced_replay
              ? enhanced_rpix(f, rv(f, 1), (uint8_t)rv(f, 2))
              : rpix(f, (uint8_t)rv(f, 1), (uint8_t)rv(f, 2));
      wd(f, pixel);
      set_sz(f, rv(f, f->dreg));
    }
    reset_prefix(f);
    return;
  }
  if (op == 0x4d) { wd(f,(sr(f)>>8)|(sr(f)<<8)); set_sz(f,rv(f,f->dreg)); reset_prefix(f); return; }
  if (op == 0x4e) { if(!(f->sfr&SFR_ALT1)) f->colr=color(f,(uint8_t)sr(f)); else f->por=(uint8_t)sr(f)&0x1f; reset_prefix(f); return; }
  if (op == 0x4f) { wd(f,~sr(f)); set_sz(f,rv(f,f->dreg)); reset_prefix(f); return; }
  if (op >= 0x50 && op <= 0x5f) { uint16_t q=(f->sfr&SFR_ALT2)?n:rv(f,n); uint32_t z=(uint32_t)sr(f)+q+((f->sfr&SFR_ALT1)&&bit(f->sfr,2)); flag(f,SFR_OV,(~(sr(f)^q)&(q^z)&0x8000)!=0); flag(f,SFR_CY,z>=0x10000); wd(f,z); set_sz(f,rv(f,f->dreg)); reset_prefix(f); return; }
  if (op >= 0x60 && op <= 0x6f) { uint16_t q=(!(f->sfr&SFR_ALT2)||(f->sfr&SFR_ALT1))?rv(f,n):n; int32_t z=(int32_t)sr(f)-q-((!(f->sfr&SFR_ALT2)&&(f->sfr&SFR_ALT1)&&!bit(f->sfr,2))?1:0); flag(f,SFR_OV,((sr(f)^q)&(sr(f)^z)&0x8000)!=0); flag(f,SFR_CY,z>=0); flag(f,SFR_S,z&0x8000); flag(f,SFR_Z,(uint16_t)z==0); if(!(f->sfr&SFR_ALT2)||!(f->sfr&SFR_ALT1)) wd(f,z); reset_prefix(f); return; }
  if (op == 0x70) { wd(f,(rv(f,7)&0xff00)|(rv(f,8)>>8)); uint16_t v=rv(f,f->dreg); flag(f,SFR_OV,v&0xc0c0); flag(f,SFR_S,v&0x8080); flag(f,SFR_CY,v&0xe0e0); flag(f,SFR_Z,v&0xf0f0); reset_prefix(f); return; }
  if (op >= 0x71 && op <= 0x7f) { uint16_t q=(f->sfr&SFR_ALT2)?n:rv(f,n); wd(f,sr(f)&((f->sfr&SFR_ALT1)?~q:q)); set_sz(f,rv(f,f->dreg)); reset_prefix(f); return; }
  if (op >= 0x80 && op <= 0x8f) { uint16_t q=(f->sfr&SFR_ALT2)?n:rv(f,n); uint16_t z=(f->sfr&SFR_ALT1)?(uint8_t)sr(f)*(uint8_t)q:(int8_t)sr(f)*(int8_t)q; wd(f,z); set_sz(f,z); reset_prefix(f); if(!(f->cfgr&0x20)) mult_clocks(f,SFX_L(f,SFX_K_MULT,f->clsr?1:2)); return; }
  if (op == 0x90) { write_ram_buffer(f,f->ramaddr,(uint8_t)sr(f)); write_ram_buffer_next(f,f->ramaddr^1,(uint8_t)(sr(f)>>8)); reset_prefix(f); return; }
  if (op >= 0x91 && op <= 0x94) { wr(f,11,rv(f,15)+n); reset_prefix(f); return; }
  if (op == 0x95) { wd(f,(int8_t)sr(f)); set_sz(f,rv(f,f->dreg)); reset_prefix(f); return; }
  if (op == 0x96) { flag(f,SFR_CY,sr(f)&1); wd(f,(uint16_t)((int16_t)sr(f)>>1)+((f->sfr&SFR_ALT1)?((sr(f)+1)>>16):0)); set_sz(f,rv(f,f->dreg)); reset_prefix(f); return; }
  if (op == 0x97) { bool c=sr(f)&1; wd(f,(bit(f->sfr,2)<<15)|(sr(f)>>1)); set_sz(f,rv(f,f->dreg)); flag(f,SFR_CY,c); reset_prefix(f); return; }
  if (op >= 0x98 && op <= 0x9d) { if(!(f->sfr&SFR_ALT1)) wr(f,15,rv(f,n)); else { f->pbr=rv(f,n)&0x7f; wr(f,15,sr(f)); f->cbr=rv(f,15)&0xfff0; flush_cache(f); } reset_prefix(f); return; }
  if (op == 0x9e) { wd(f,sr(f)&0xff); flag(f,SFR_S,rv(f,f->dreg)&0x80); flag(f,SFR_Z,rv(f,f->dreg)==0); reset_prefix(f); return; }
  if (op == 0x9f) { int32_t z=(int16_t)sr(f)*(int16_t)rv(f,6); if(f->sfr&SFR_ALT1) wr(f,4,z); wd(f,z>>16); set_sz(f,rv(f,f->dreg)); flag(f,SFR_CY,z&0x8000); reset_prefix(f); step_clocks(f,SFX_K_MULT,((f->cfgr&0x20)?3:7)*SFX_L(f,SFX_K_MULT,f->clsr?1:2)); return; }
  if (op >= 0xa0 && op <= 0xaf) { if(f->sfr&SFR_ALT1){ f->ramaddr=(uint16_t)pipe_ram_operand(f)<<1; wr(f,n,read_ram_buffer(f,f->ramaddr)|((uint16_t)read_ram_buffer(f,f->ramaddr^1)<<8)); ram_load_stall(f,2); } else if(f->sfr&SFR_ALT2){ f->ramaddr=(uint16_t)pipe_ram_operand(f)<<1; write_ram_buffer(f,f->ramaddr,(uint8_t)rv(f,n)); write_ram_buffer_next(f,f->ramaddr^1,(uint8_t)(rv(f,n)>>8)); } else wr(f,n,(int8_t)pipe(f)); reset_prefix(f); return; }
  if (op >= 0xb0 && op <= 0xbf) { if(!(f->sfr&SFR_B)) f->sreg=n; else { wd(f,rv(f,n)); flag(f,SFR_OV,rv(f,f->dreg)&0x80); set_sz(f,rv(f,f->dreg)); reset_prefix(f); } return; }
  if (op == 0xc0) { wd(f,sr(f)>>8); flag(f,SFR_S,rv(f,f->dreg)&0x80); flag(f,SFR_Z,rv(f,f->dreg)==0); reset_prefix(f); return; }
  if (op >= 0xc1 && op <= 0xcf) { uint16_t q=(f->sfr&SFR_ALT2)?n:rv(f,n); wd(f,(f->sfr&SFR_ALT1)?(sr(f)^q):(sr(f)|q)); set_sz(f,rv(f,f->dreg)); reset_prefix(f); return; }
  if (op >= 0xd0 && op <= 0xde) { wr(f,n,rv(f,n)+1); set_sz(f,rv(f,n)); reset_prefix(f); return; }
  if (op == 0xdf) { if(!(f->sfr&SFR_ALT2)) f->colr=color(f,read_rom_buffer(f)); else if(!(f->sfr&SFR_ALT1)){ sync_ram(f); f->rambr=sr(f)&1; } else { sync_rom(f); f->rombr=sr(f)&0x7f; } reset_prefix(f); return; }
  if (op >= 0xe0 && op <= 0xee) { wr(f,n,rv(f,n)-1); set_sz(f,rv(f,n)); reset_prefix(f); return; }
  if (op == 0xef) { uint8_t q=read_rom_buffer(f); switch(a){case 0:wd(f,q);break;case 1:wd(f,(q<<8)|(uint8_t)sr(f));break;case 2:wd(f,(sr(f)&0xff00)|q);break;default:wd(f,(int8_t)q);break;} reset_prefix(f); return; }
  if (op >= 0xf0) { if(f->sfr&SFR_ALT1){ f->ramaddr=pipe_ram_operand(f); f->ramaddr|=(uint16_t)pipe_ram_operand(f)<<8; wr(f,n,read_ram_buffer(f,f->ramaddr)|((uint16_t)read_ram_buffer(f,f->ramaddr^1)<<8)); ram_load_stall(f,2); } else if(f->sfr&SFR_ALT2){ f->ramaddr=pipe_ram_operand(f); f->ramaddr|=(uint16_t)pipe_ram_operand(f)<<8; write_ram_buffer(f,f->ramaddr,(uint8_t)rv(f,n)); write_ram_buffer_next(f,f->ramaddr^1,(uint8_t)(rv(f,n)>>8)); } else { uint8_t lo=pipe(f); wr(f,n,lo|((uint16_t)pipe(f)<<8)); } reset_prefix(f); return; }
}

/* Run the title hook for the instruction about to execute, if one is armed.
 * Returns true when the hook redirected: the pipeline then holds the
 * redirect target, R15 points past it, and the hooked opcode is dropped. */
static bool run_pc_hook(SuperFx *f) {
  const uint32_t pc = f->pipeline_pc;
  if (pc == UINT32_MAX) return false;
  for (unsigned i = 0; i < f->pc_hook_count; i++) {
    const struct SuperFxPcHookSlot *s = &f->pc_hooks[i];
    if (s->pc24 != pc) continue;
    f->redirect_pending = false;
    s->hook(f, pc, s->context);
    if (!f->redirect_pending) return false;
    f->redirect_pending = false;
    const uint16_t target = f->redirect_pc;
    f->pipeline_pc = ((uint32_t)f->pbr << 16) | target;
    f->pipeline = read_opcode(f, target);
    wr(f, 15, (uint16_t)(target + 1u));
    f->r[15].modified = false;
    return true;
  }
  return false;
}

/* Build switch: compile the trace ring write in at all (default yes). Whether a run writes it is chosen once at run time
 * (superfx_set_trace / SNESRECOMP_CRASH_LOG / a debug-rings build) and selects the traced step, so the untraced loop has no
 * trace work and no test. */
#ifndef SNESRECOMP_SUPERFX_TRACE
#define SNESRECOMP_SUPERFX_TRACE 1
#endif

/* The instruction proper: the fetch of the next byte, the instruction, and the register-modified rules of GSU::main (superfx.cpp:25-40). */
#if defined(__GNUC__)
__attribute__((always_inline))
#endif
static inline void run_body(SuperFx *f, uint8_t op) {
  f->pipeline_pc=((uint32_t)f->pbr<<16)|rv(f,15);
  f->pipeline=read_opcode(f,rv(f,15));
  f->r[15].modified=false;
  instruction(f,op);
#if SFX_FPGA
  f->fill_owed = 0;
#endif
  if(f->r[14].modified){ f->r[14].modified=false; update_rom_buffer(f); }
  if(f->r[15].modified) f->r[15].modified=false; else wr(f,15,rv(f,15)+1), f->r[15].modified=false;
  if (f->time) f->time->insn(f->time->ctx, 1);
}

/* One instruction. `hooked` and `traced` are constants in each instantiation: the plain one (the sync loop of a core
 * without PC hooks) has no hook test at all; the generic run_one keeps it; the traced one also writes the debug server's
 * last-256-instruction ring. The instruction counter stays in all. */
#if defined(__GNUC__)
__attribute__((always_inline))
#endif
static inline bool run_begin(SuperFx *f, const bool hooked, const bool traced, uint8_t *opp) {
  if (hooked && f->pc_hook_count && run_pc_hook(f)) return false;
  uint8_t op=f->pipeline;
  uint64_t sequence=++f->instruction_count;
#if SNESRECOMP_SUPERFX_TRACE
  if (traced) {
    SuperFxTraceEntry *trace=&f->trace[sequence&255];
    trace->sequence=sequence;
    trace->r15=rv(f,15);
    trace->sfr=f->sfr;
    trace->pbr=f->pbr;
    trace->opcode=op;
  }
#else
  (void)traced; (void)sequence;
#endif
  *opp=op;
  if (f->time) f->time->insn(f->time->ctx, 0);
  return true;
}
#if defined(__GNUC__)
__attribute__((always_inline))
#endif
static inline void run_one_impl(SuperFx *f, const bool hooked, const bool traced) {
  if (!(f->sfr & SFR_G)) { step_clocks(f, SFX_K_IDLE, SFX_L(f, SFX_K_IDLE, 6)); return; }
  uint8_t op;
  if (!run_begin(f, hooked, traced, &op)) return;
  run_body(f, op);
}
static void run_one(SuperFx *f) { run_one_impl(f, true, false); }
/* Only for a core whose pc_hook_count is 0 for the whole loop (superfx_sync selects it). */
static void run_one_plain(SuperFx *f) { run_one_impl(f, false, false); }
/* The crash-log loop's step: hooked as the generic one, and the trace ring written. */
static void run_one_traced(SuperFx *f) { run_one_impl(f, true, true); }
