/* Inert coprocessor entry points so a test can link the real cart.c without
 * the coprocessor implementations. Plain LoROM/HiROM carts never reach them. */
#ifndef CART_COPROCESSOR_STUBS_H
#define CART_COPROCESSOR_STUBS_H

#include <stdbool.h>
#include <stdint.h>

#include "snes/cart.h"
#include "snes/cx4.h"
#include "snes/dsp1.h"
#include "snes/sa1.h"
#include "snes/sdd1.h"
#include "snes/superfx.h"

#define STUB_UNUSED(x) ((void)(x))

Cx4 *cx4_create(const uint8_t *r, uint32_t n, uint8_t *m, uint32_t s) {
  STUB_UNUSED(r); STUB_UNUSED(n); STUB_UNUSED(m); STUB_UNUSED(s); return NULL;
}
void cx4_destroy(Cx4 *c) { STUB_UNUSED(c); }
int cx4_load_firmware(Cx4 *c, const char *p) { STUB_UNUSED(c); STUB_UNUSED(p); return 0; }
int cx4_owns_bus(const Cx4 *c) { STUB_UNUSED(c); return 0; }
uint8_t cx4_read(Cx4 *c, uint16_t a) { STUB_UNUSED(c); STUB_UNUSED(a); return 0; }
uint8_t cx4_read_vector_override(Cx4 *c, uint16_t a) { STUB_UNUSED(c); STUB_UNUSED(a); return 0; }
int cx4_vector_override_applies(const Cx4 *c, uint16_t a) { STUB_UNUSED(c); STUB_UNUSED(a); return 0; }
void cx4_buslog_access(Cx4 *c, uint64_t m, uint8_t b, uint16_t a, uint8_t v, int w) {
  STUB_UNUSED(c); STUB_UNUSED(m); STUB_UNUSED(b); STUB_UNUSED(a); STUB_UNUSED(v); STUB_UNUSED(w);
}
uint64_t cx4_clock(const Cx4 *c) { STUB_UNUSED(c); return 0; }
int cx4_lazy_ok(const Cx4 *c) { STUB_UNUSED(c); return 1; }
int cx4_irq_possible(const Cx4 *c) { STUB_UNUSED(c); return 0; }
int cx4_irq_pending(const Cx4 *c) { STUB_UNUSED(c); return 0; }
const volatile uint8_t *cx4_irq_line_ptr(const Cx4 *c) { STUB_UNUSED(c); return NULL; }
void cx4_saveload_clock(Cx4 *c, struct SaveLoadInfo *s) { STUB_UNUSED(c); STUB_UNUSED(s); }
void cx4_sync(Cx4 *c, uint64_t t) { STUB_UNUSED(c); STUB_UNUSED(t); }
void cx4_write(Cx4 *c, uint16_t a, uint8_t v) { STUB_UNUSED(c); STUB_UNUSED(a); STUB_UNUSED(v); }

Dsp1 *dsp1_create(void) { return NULL; }
void dsp1_destroy(Dsp1 *d) { STUB_UNUSED(d); }
int dsp1_load_firmware(Dsp1 *d, const char *p) { STUB_UNUSED(d); STUB_UNUSED(p); return 0; }
int dsp1_load_variant_firmware(Dsp1 *d, int v, const char *p) { STUB_UNUSED(d); STUB_UNUSED(v); STUB_UNUSED(p); return 0; }
uint8_t dsp1_read(Dsp1 *d, uint16_t a) { STUB_UNUSED(d); STUB_UNUSED(a); return 0; }
uint64_t dsp1_clock(const Dsp1 *d) { STUB_UNUSED(d); return 0; }
void dsp1_saveload_clock(Dsp1 *d, struct SaveLoadInfo *s) { STUB_UNUSED(d); STUB_UNUSED(s); }
void dsp1_sync(Dsp1 *d, uint64_t t) { STUB_UNUSED(d); STUB_UNUSED(t); }
void dsp1_write(Dsp1 *d, uint16_t a, uint8_t v) { STUB_UNUSED(d); STUB_UNUSED(a); STUB_UNUSED(v); }

Sa1 *sa1_create(uint8_t *r, uint32_t n, uint8_t *m, uint32_t s) {
  STUB_UNUSED(r); STUB_UNUSED(n); STUB_UNUSED(m); STUB_UNUSED(s); return NULL;
}
void sa1_destroy(Sa1 *s) { STUB_UNUSED(s); }
uint8_t *sa1_cpu_memory_ptr(Sa1 *s, uint8_t b, uint16_t a) {
  STUB_UNUSED(s); STUB_UNUSED(b); STUB_UNUSED(a); return NULL;
}
uint8_t sa1_cpu_read(Sa1 *s, uint8_t b, uint16_t a, uint8_t ob) {
  STUB_UNUSED(s); STUB_UNUSED(b); STUB_UNUSED(a); return ob;
}
void sa1_cpu_write(Sa1 *s, uint8_t b, uint16_t a, uint8_t d) {
  STUB_UNUSED(s); STUB_UNUSED(b); STUB_UNUSED(a); STUB_UNUSED(d);
}
void sa1_set_cpu_bus_address(Sa1 *s, uint32_t a) { STUB_UNUSED(s); STUB_UNUSED(a); }
void sa1_note_cpu_cycle(Sa1 *s, uint64_t t, uint32_t n, uint32_t a, Sa1CpuCycleKind k) {
  STUB_UNUSED(s); STUB_UNUSED(t); STUB_UNUSED(n); STUB_UNUSED(a); STUB_UNUSED(k);
}
void sa1_note_cpu_pattern(Sa1 *s, uint64_t t, const Sa1Pattern *p) { STUB_UNUSED(s); STUB_UNUSED(t); STUB_UNUSED(p); }
void sa1_sync(Sa1 *s, uint64_t t) { STUB_UNUSED(s); STUB_UNUSED(t); }
void sa1_sync_at(Sa1 *s, uint64_t t, uint32_t a) { STUB_UNUSED(s); STUB_UNUSED(t); STUB_UNUSED(a); }
bool sa1_timing_is_accurate(void) { return true; }
void sa1_catch_up(Sa1 *s) { STUB_UNUSED(s); }
void sa1_cpu_log_reset(Sa1 *s) { STUB_UNUSED(s); }

Sdd1 *sdd1_create(const uint8_t *r, uint32_t n, uint8_t *m, uint32_t s) {
  STUB_UNUSED(r); STUB_UNUSED(n); STUB_UNUSED(m); STUB_UNUSED(s); return NULL;
}
void sdd1_destroy(Sdd1 *s) { STUB_UNUSED(s); }
bool sdd1_cpu_read(Sdd1 *s, uint32_t a, uint8_t *d) { STUB_UNUSED(s); STUB_UNUSED(a); STUB_UNUSED(d); return false; }
uint32_t sdd1_lorom_window_offset(Sdd1 *s, uint8_t b, uint16_t a) {
  STUB_UNUSED(s); STUB_UNUSED(b); STUB_UNUSED(a); return 0;
}
uint32_t sdd1_mmc_offset(Sdd1 *s, uint32_t a) { STUB_UNUSED(s); STUB_UNUSED(a); return 0; }
uint8_t sdd1_mmc_read(Sdd1 *s, uint32_t a) { STUB_UNUSED(s); STUB_UNUSED(a); return 0; }
uint8_t sdd1_read(Sdd1 *s, uint16_t a) { STUB_UNUSED(s); STUB_UNUSED(a); return 0; }
uint8_t sdd1_read_open(Sdd1 *s, uint16_t a, uint8_t o) { STUB_UNUSED(s); STUB_UNUSED(a); return o; }
void sdd1_sync(Sdd1 *s, uint64_t t) { STUB_UNUSED(s); STUB_UNUSED(t); }
void sdd1_write(Sdd1 *s, uint16_t a, uint8_t v) { STUB_UNUSED(s); STUB_UNUSED(a); STUB_UNUSED(v); }

SuperFx *superfx_create(uint8_t *r, uint32_t n, uint8_t *m, uint32_t s) {
  STUB_UNUSED(r); STUB_UNUSED(n); STUB_UNUSED(m); STUB_UNUSED(s); return NULL;
}
void superfx_destroy(SuperFx *f) { STUB_UNUSED(f); }
uint8_t superfx_cpu_read_io(SuperFx *f, uint16_t a) { STUB_UNUSED(f); STUB_UNUSED(a); return 0; }
uint8_t superfx_cpu_read_ram(SuperFx *f, uint32_t a, uint8_t ob) { STUB_UNUSED(f); STUB_UNUSED(a); return ob; }
uint8_t superfx_cpu_read_rom(SuperFx *f, uint32_t a, uint8_t ob) { STUB_UNUSED(f); STUB_UNUSED(a); return ob; }
void superfx_cpu_write_io(SuperFx *f, uint16_t a, uint8_t v) { STUB_UNUSED(f); STUB_UNUSED(a); STUB_UNUSED(v); }
void superfx_cpu_write_ram(SuperFx *f, uint32_t a, uint8_t v) { STUB_UNUSED(f); STUB_UNUSED(a); STUB_UNUSED(v); }
bool superfx_lazy_ok(const SuperFx *f) { STUB_UNUSED(f); return true; }
bool superfx_irq_possible(const SuperFx *f) { STUB_UNUSED(f); return false; }
void superfx_sync(SuperFx *f, uint64_t t) { STUB_UNUSED(f); STUB_UNUSED(t); }

/* the two-way queue's link and the quiet horizons of an ack (cart.c) */
void superfx_set_link(SuperFx *f, struct AnnounceChannel *l) { STUB_UNUSED(f); STUB_UNUSED(l); }
uint64_t superfx_quiet_until(const SuperFx *f, uint64_t n) { STUB_UNUSED(f); return n; }
void cx4_set_link(Cx4 *c, struct AnnounceChannel *l) { STUB_UNUSED(c); STUB_UNUSED(l); }
uint64_t cx4_quiet_until(const Cx4 *c, uint64_t n) { STUB_UNUSED(c); return n; }
uint64_t dsp1_quiet_until(const Dsp1 *d, uint64_t n) { STUB_UNUSED(d); return n; }
void sa1_set_link(Sa1 *s, struct AnnounceChannel *l) { STUB_UNUSED(s); STUB_UNUSED(l); }
uint64_t sa1_frontier(const Sa1 *s) { STUB_UNUSED(s); return 0; }
void sa1_queue_enable(Sa1 *s) { STUB_UNUSED(s); }
bool sa1_queue_high(const Sa1 *s) { STUB_UNUSED(s); return false; }
void sa1_queue_stats(const Sa1 *s, uint64_t o[6]) { STUB_UNUSED(s); for (int i = 0; i < 6; i++) o[i] = 0; }
void sa1_catch_up_stats(uint64_t o[16]) { for (int i = 0; i < 16; i++) o[i] = 0; }
bool sa1_deferred(const Sa1 *s) { STUB_UNUSED(s); return false; }
bool sa1_irq_line_now(const Sa1 *s) { STUB_UNUSED(s); return false; }
uint64_t sa1_ack_horizon(const Sa1 *s) { STUB_UNUSED(s); return 0; }

#endif
