/* msu1_chip.c: the MSU-1 chip of the new core (msu1_chip.h). Behavior from bsnes v115 sfc/coprocessor/msu1/msu1.cpp (line numbers below); no time in the leaf. */
#define _POSIX_C_SOURCE 200809L
#define _FILE_OFFSET_BITS 64
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include "msu1_chip.h"

/* ---- a file as nall's file_buffer / vfs::file read it (nall/file-buffer.hpp:59-65 read, :135-155 seek, :177-180 end) ---- */
static void file_close(Msu1File *f) { if (f->f) fclose(f->f); memset(f, 0, sizeof *f); }
static int file_open(Msu1File *f, const char *path) {
  file_close(f);
  struct stat st;
  if (stat(path, &st) != 0 || !S_ISREG(st.st_mode)) return 0;
  f->f = fopen(path, "rb");
  if (!f->f) return 0;
  f->size = (uint64_t)st.st_size; f->off = 0;
  return 1;
}
static int file_end(const Msu1File *f) { return !f->f || f->off >= f->size; }
static void file_seek(Msu1File *f, uint64_t off) {
  if (!f->f) return;
  if (off > f->size) off = f->size;   /* a read-only file cannot seek past its end */
  if (off != f->off) fseeko(f->f, (off_t)off, SEEK_SET);
  f->off = off;
}
static uint8_t file_read(Msu1File *f) {
  if (!f->f || f->off >= f->size) return 0;
  const int v = fgetc(f->f);
  f->off++;
  return v < 0 ? 0 : (uint8_t)v;
}
static uint64_t file_readl(Msu1File *f, unsigned n) { uint64_t d = 0; for (unsigned i = 0; i < n; i++) d |= (uint64_t)file_read(f) << (i * 8); return d; }
static uint64_t file_readm(Msu1File *f, unsigned n) { uint64_t d = 0; while (n--) { d <<= 8; d |= file_read(f); } return d; }

/* ---- lifecycle ---- */
/* msu1.cpp:93-110 audioOpen: the track file named by io.audioTrack; a file of at least 8 bytes that starts with "MSU1" (read big-endian: 0x4d535531) is the track, its loop offset 8 + 4 * the next 4 bytes read
 * little-endian (kept in 32 bits: msu1.hpp io.audioLoopOffset), 8 when it lies past the file's end; the error flag is cleared and the file is positioned at io.audioPlayOffset. Any other file, or none, sets the error flag. */
static void audio_open(Msu1Chip *c) {
  char path[1100];
  file_close(&c->audio);
  snprintf(path, sizeof path, "%s-%u.pcm", c->base, (unsigned)c->track);
  if (file_open(&c->audio, path)) {
    if (c->audio.size >= 8) {
      const uint32_t header = (uint32_t)file_readm(&c->audio, 4);
      if (header == 0x4d535531u) {
        c->loop_off = (uint32_t)(8u + file_readl(&c->audio, 4) * 4u);
        if (c->loop_off > c->audio.size) c->loop_off = 8;
        c->err = 0;
        file_seek(&c->audio, c->play_off);
        return;
      }
    }
    file_close(&c->audio);
  }
  c->err = 1;
}
/* msu1.cpp:85-91 dataOpen */
static void data_open(Msu1Chip *c) {
  char path[1100];
  snprintf(path, sizeof path, "%s.msu", c->base);
  if (file_open(&c->data, path)) file_seek(&c->data, c->data_read);
}
/* msu1.cpp:59-83 power() */
void msu1_chip_power(Msu1Chip *c) {
  c->data_seek = 0; c->data_read = 0;
  c->play_off = 0; c->loop_off = 0;
  c->track = 0; c->volume = 0;
  c->resume_track = ~0u; c->resume_off = 0;
  c->err = 0; c->play = 0; c->repeat = 0; c->audio_busy = 0; c->data_busy = 0;
  data_open(c);
  audio_open(c);
}
/* msu1.cpp:54-77 serialize(): the registers are the state (the owner stores and loads them: msu1_chip_regs), then dataOpen() and audioOpen() reopen the files: the data file at io.dataReadOffset, the track
 * (the error flag and the loop offset recomputed from it) at io.audioPlayOffset */
void msu1_chip_reload(Msu1Chip *c) { data_open(c); audio_open(c); }
int msu1_chip_open(Msu1Chip *c, const char *base) {
  char path[1100];
  const Msu1Time *t = c->time;
  memset(c, 0, sizeof *c);
  c->time = t;
  if (snprintf(path, sizeof path, "%s.msu", base) >= (int)sizeof path || strlen(base) >= sizeof c->base) return 0;
  struct stat st;
  if (stat(path, &st) != 0 || !S_ISREG(st.st_mode)) return 0;   /* sfc/cartridge/load.cpp:72: the data file decides whether the chip is there */
  snprintf(c->base, sizeof c->base, "%s", base);
  msu1_chip_power(c);
  return 1;
}
void msu1_chip_close(Msu1Chip *c) { file_close(&c->data); file_close(&c->audio); }
void msu1_chip_set_time(Msu1Chip *c, const Msu1Time *t) { c->time = t; }

/* ---- the registers (msu1.cpp:112-180); the owner has brought the chip to the access's clock (cpu.synchronizeCoprocessors, :113, :143) ---- */
uint8_t msu1_chip_read(Msu1Chip *c, unsigned reg) {
  uint8_t v = 0;
  c->reads++;
  switch (reg & 7) {
    case 0: v = (uint8_t)(2u | (unsigned)c->err << 3 | (unsigned)c->play << 4 | (unsigned)c->repeat << 5 | (unsigned)c->audio_busy << 6 | (unsigned)c->data_busy << 7); break;   /* :116-124, Revision 2 (msu1.hpp) */
    case 1:   /* :125-130 */
      if (c->data_busy || !c->data.f || file_end(&c->data)) v = 0;
      else { c->data_read++; v = file_read(&c->data); }
      break;
    case 2: v = 'S'; break; case 3: v = '-'; break; case 4: v = 'M'; break; case 5: v = 'S'; break; case 6: v = 'U'; break; default: v = '1'; break;   /* :131-136 */
  }
  if (c->time && c->time->step) c->time->step(c->time->ctx, MSU1_K_REG, c->time->len[MSU1_K_REG]);
  return v;
}
void msu1_chip_write(Msu1Chip *c, unsigned reg, uint8_t v) {
  c->writes++;
  switch (reg & 7) {
    case 0: c->data_seek = (c->data_seek & 0xffffff00u) | (uint32_t)v << 0; break;
    case 1: c->data_seek = (c->data_seek & 0xffff00ffu) | (uint32_t)v << 8; break;
    case 2: c->data_seek = (c->data_seek & 0xff00ffffu) | (uint32_t)v << 16; break;
    case 3: c->data_seek = (c->data_seek & 0x00ffffffu) | (uint32_t)v << 24;
      c->data_read = c->data_seek;
      if (c->data.f) file_seek(&c->data, c->data_read);
      break;
    case 4: c->track = (uint16_t)((c->track & 0xff00u) | v); break;
    case 5: c->track = (uint16_t)((c->track & 0x00ffu) | (unsigned)v << 8);
      c->play = 0; c->repeat = 0;
      c->play_off = 8;
      if (c->track == c->resume_track) { c->play_off = c->resume_off; c->resume_track = ~0u; c->resume_off = 0; }
      audio_open(c);
      break;
    case 6: c->volume = v; break;
    default:   /* :168-178 */
      if (!c->audio_busy && !c->err) {
        c->play = v & 1; c->repeat = (v >> 1) & 1;
        if (!c->play && (v & 4)) { c->resume_track = c->track; c->resume_off = c->play_off; }
      }
      break;
  }
  if (c->time && c->time->step) c->time->step(c->time->ctx, MSU1_K_REG, c->time->len[MSU1_K_REG]);
}

/* ---- the stream (msu1.cpp:21-48 main(), one tick of the 44,100 Hz clock) ---- */
void msu1_chip_set_credit(Msu1Chip *c, int64_t n) { c->budget = n; }
int64_t msu1_chip_credit(const Msu1Chip *c) { return c->budget; }
/* the kind of the next tick, from the state */
static unsigned next_kind(const Msu1Chip *c) {
  if (!c->play) return MSU1_K_IDLE;
  if (!c->audio.f || file_end(&c->audio)) return MSU1_K_END;
  return MSU1_K_STREAM;
}
static void tick_effect(Msu1Chip *c, unsigned kind) {
  if (kind == MSU1_K_IDLE) return;
  if (kind == MSU1_K_END) {
    if (!c->audio.f) { c->play = 0; return; }                                     /* :40-42 */
    if (!c->repeat) { c->play = 0; c->play_off = 8; file_seek(&c->audio, 8); }    /* :28-30 */
    else { c->play_off = c->loop_off; file_seek(&c->audio, c->loop_off); }        /* :31-32 */
    return;
  }
  c->play_off += 4;                                                               /* :35 */
  const int16_t l = (int16_t)file_readl(&c->audio, 2), r = (int16_t)file_readl(&c->audio, 2);
  const double left = (double)l / 32768.0 * (double)c->volume / 255.0, right = (double)r / 32768.0 * (double)c->volume / 255.0;   /* :36-37 */
  c->frames++;
  if (c->time && c->time->frame) c->time->frame(c->time->ctx, (float)left, (float)right);
}
void msu1_chip_sync(Msu1Chip *c) {
  const Msu1Time *t = c->time;
  const int64_t li = t->len[MSU1_K_IDLE];
  while (c->budget > 0) {
    unsigned kind = next_kind(c);
    Msu1StepPred pred;
    if (kind == MSU1_K_IDLE) {   /* the ticks the credit covers (whole ones: the last may overdraw it): nothing changes while no track plays, so they are one step */
      int64_t k = (c->budget + li - 1) / li;
      if (k > (1 << 20)) k = 1 << 20;
      pred = (Msu1StepPred){ MSU1_K_IDLE, (uint32_t)(k * li) };
      if (t->decode) t->decode(t->ctx, &pred, 1);
      t->insn(t->ctx, 0);
      c->ticks += (uint64_t)k; c->idle_runs++;
      c->budget -= k * li;
      t->step(t->ctx, MSU1_K_IDLE, (unsigned)(k * li));
      t->insn(t->ctx, 1);
      continue;
    }
    const unsigned len = t->len[kind];
    pred = (Msu1StepPred){ (uint8_t)kind, len };
    if (t->decode) t->decode(t->ctx, &pred, 1);
    t->insn(t->ctx, 0);
    tick_effect(c, kind);   /* the tick's effects are made at its start (msu1.cpp:21-45: the work, then step(1)) */
    c->ticks++;
    c->budget -= (int64_t)len;
    t->step(t->ctx, kind, len);
    t->insn(t->ctx, 1);
  }
}
