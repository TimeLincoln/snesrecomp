/* gpu_ppu.c: see gpu_ppu.h. */
#define _POSIX_C_SOURCE 200809L
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "gpu_ppu.h"
#include "gpu_vk.h"
#include "ppu_brightness.h"

/* pass A, SPIR-V from shaders/ppu_pass_a.comp (glslc at build time, -mfmt=c) */
static const uint32_t k_pass_a[] =
#include "ppu_pass_a.spv.inc"
;

/* The GPU line record: 16 uint (ppu_pass_a.comp reads the same layout) */
enum {
  LR_WORDS = 16,
  LR_GPU = 1u, LR_SPRITES = 2u,
  VRAM_WORDS = 0x8000 / 2, CGRAM_WORDS = 0x100 / 2, OBJ_WORDS = 256 / 2,
};

struct GpuPpu {
  GpuVk vk;
  GpuVkCompute pass;
  GpuVkBuffer lines, vram, cgram, obj, out;
  VkCommandBuffer cmd;
  VkFence fence;
  VkQueryPool queries;
  Ppu *work;                         /* the walk's private PPU */
  uint32_t *sw_rows;                 /* the software lines (the walk's render buffer) */
  uint8_t canon[16][32 + 31], canon_half[16][32 * 2];
  GpuPpuStats st;
};

static double now_ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (double)t.tv_sec * 1e3 + (double)t.tv_nsec * 1e-6; }

static void destroy_vk(GpuPpu *g) {
  if (!g->vk.device) return;
  vkDeviceWaitIdle(g->vk.device);
  if (g->queries) vkDestroyQueryPool(g->vk.device, g->queries, NULL);
  if (g->fence) vkDestroyFence(g->vk.device, g->fence, NULL);
  if (g->cmd) vkFreeCommandBuffers(g->vk.device, g->vk.pool, 1, &g->cmd);
  gpu_vk_compute_free(&g->vk, &g->pass);
  gpu_vk_buffer_free(&g->vk, &g->lines); gpu_vk_buffer_free(&g->vk, &g->vram); gpu_vk_buffer_free(&g->vk, &g->cgram);
  gpu_vk_buffer_free(&g->vk, &g->obj); gpu_vk_buffer_free(&g->vk, &g->out);
  gpu_vk_close(&g->vk);
}

GpuPpu *gpu_ppu_create(int prefer, char *why, size_t why_len) {
  GpuPpu *g = calloc(1, sizeof *g);
  if (!g || !(g->work = calloc(1, sizeof *g->work)) || !(g->sw_rows = calloc(GPU_PPU_WIDTH * GPU_PPU_HEIGHT, 4))) {
    if (why && why_len) snprintf(why, why_len, "out of memory");
    if (g) { free(g->work); free(g); }
    return NULL;
  }
  GpuVkOpts o = { prefer == GPU_PPU_PREFER_CPU ? GPU_VK_PREFER_CPU : prefer == GPU_PPU_PREFER_GPU ? GPU_VK_PREFER_GPU : GPU_VK_PREFER_AUTO, NULL, 0, NULL, NULL };
  if (!gpu_vk_open(&g->vk, &o, why, why_len)) { free(g->work); free(g->sw_rows); free(g); return NULL; }
  const char *step = NULL;
  if (!gpu_vk_buffer(&g->vk, &g->lines, GPU_PPU_HEIGHT * LR_WORDS * 4, 0) || !gpu_vk_buffer(&g->vk, &g->vram, (VkDeviceSize)GPU_PPU_VRAM_EPOCHS * VRAM_WORDS * 4, 0) ||
      !gpu_vk_buffer(&g->vk, &g->cgram, GPU_PPU_HEIGHT * CGRAM_WORDS * 4, 0) || !gpu_vk_buffer(&g->vk, &g->obj, GPU_PPU_HEIGHT * OBJ_WORDS * 4, 0) ||
      !gpu_vk_buffer(&g->vk, &g->out, GPU_PPU_WIDTH * GPU_PPU_HEIGHT * 4, 1)) step = "buffer allocation";
  const GpuVkBuffer bufs[5] = { g->lines, g->vram, g->cgram, g->obj, g->out };
  if (!step && !gpu_vk_compute(&g->vk, &g->pass, k_pass_a, sizeof k_pass_a, 5, bufs, 8)) step = "the pass A pipeline";
  VkCommandBufferAllocateInfo cai = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, NULL, g->vk.pool, VK_COMMAND_BUFFER_LEVEL_PRIMARY, 1 };
  if (!step && vkAllocateCommandBuffers(g->vk.device, &cai, &g->cmd) != VK_SUCCESS) { g->cmd = NULL; step = "a command buffer"; }
  VkFenceCreateInfo fci = { VK_STRUCTURE_TYPE_FENCE_CREATE_INFO, NULL, 0 };
  if (!step && vkCreateFence(g->vk.device, &fci, NULL, &g->fence) != VK_SUCCESS) { g->fence = VK_NULL_HANDLE; step = "a fence"; }
  if (!step && g->vk.caps.timestamps) {
    VkQueryPoolCreateInfo qci = { VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO, NULL, 0, VK_QUERY_TYPE_TIMESTAMP, 2, 0 };
    if (vkCreateQueryPool(g->vk.device, &qci, NULL, &g->queries) != VK_SUCCESS) g->queries = VK_NULL_HANDLE;
  }
  if (step) {
    if (why && why_len) snprintf(why, why_len, "%s failed on %s", step, g->vk.props.deviceName);
    destroy_vk(g); free(g->work); free(g->sw_rows); free(g);
    return NULL;
  }
  for (unsigned l = 0; l < 16; l++) {
    for (unsigned i = 0; i < 32; i++) g->canon[l][i] = g->canon_half[l][2 * i] = g->canon_half[l][2 * i + 1] = ppu_brightness_level(i, l);
    memset(&g->canon[l][32], g->canon[l][31], 31);
  }
  return g;
}

void gpu_ppu_destroy(GpuPpu *g) {
  if (!g) return;
  destroy_vk(g);
  free(g->work); free(g->sw_rows); free(g);
}

const char *gpu_ppu_device_name(const GpuPpu *g) { return g ? g->vk.props.deviceName : "none"; }

const char *gpu_ppu_reason_name(int r) {
  static const char *const n[GPU_PPU_SW_COUNT] = { "renderer", "host", "split", "mode", "mosaic", "epochs", "brightness" };
  return r >= 0 && r < GPU_PPU_SW_COUNT ? n[r] : "?";
}

/* host policies that change the software drawing (widescreen and host compositions): those lines are the software walk's */
static int host_policy(const Ppu *p, int line) {
  if (p->extraLeftCur | p->extraRightCur | p->extraLeftRight | p->extraBottomCur | p->extraFrameLeft | p->extraFrameRight) return 1;
  if (p->renderVram || p->extraObjectCount || p->widescreenLineEnhancer || (p->hiresBuffer && PPU_pseudoHires(p))) return 1;
  if (p->wsLayerMirror | p->wsLayerRepeat) return 1;
  for (unsigned s = 0; s < kPpuOverlaySource_Count; s++) if (p->overlayRenderBuffer[s]) return 1;
  for (unsigned l = 0; l < 4; l++) if (PpuWidescreenLayerRepeatBandActive(p, l, line) || PpuWidescreenLayerStretchBandActive(p, l, line)) return 1;
  return 0;
}

/* the span renderer draws this line (PpuDrawVisibleLine's choice), so a forced blank is a black row */
static int span_line(const Ppu *p) {
  const unsigned m = PPU_mode(p);
  return (m <= 3 || m == 7) && !(m == 7 && (PPU_m7extBg(p) || PPU_directColor(p))) && !(p->hiresBuffer && PPU_pseudoHires(p));
}

static void pack_line(uint32_t *w, const Ppu *p, uint32_t flags, uint32_t vepoch, uint32_t cepoch, uint32_t objrow, uint32_t line) {
  w[0] = p->inidisp | (uint32_t)p->bgmode << 8 | (uint32_t)p->mosaic << 16 | (uint32_t)p->setini << 24;
  w[1] = p->bgXsc[0] | (uint32_t)p->bgXsc[1] << 8 | (uint32_t)p->bgXsc[2] << 16 | (uint32_t)p->bgXsc[3] << 24;
  w[2] = p->bgTileAdr | (uint32_t)p->fixedColor << 16;
  for (int l = 0; l < 4; l++) w[3 + l] = p->hScroll[l] | (uint32_t)p->vScroll[l] << 16;
  w[7] = p->windowsel;
  w[8] = p->window1left | (uint32_t)p->window1right << 8 | (uint32_t)p->window2left << 16 | (uint32_t)p->window2right << 24;
  w[9] = p->wbgobjlog | (uint32_t)p->screenEnabled[0] << 16 | (uint32_t)p->screenEnabled[1] << 24;
  w[10] = p->screenWindowed[0] | (uint32_t)p->screenWindowed[1] << 8 | (uint32_t)p->cgadsub << 16 | (uint32_t)p->cgwsel << 24;
  w[11] = flags; w[12] = vepoch; w[13] = cepoch; w[14] = objrow; w[15] = line;
}

static int dispatch(GpuPpu *g, unsigned rows) {
  VkCommandBuffer c = g->cmd;
  if (vkResetCommandBuffer(c, 0) != VK_SUCCESS) return 0;
  VkCommandBufferBeginInfo bi = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO, NULL, VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT, NULL };
  if (vkBeginCommandBuffer(c, &bi) != VK_SUCCESS) return 0;
  if (g->queries) { vkCmdResetQueryPool(c, g->queries, 0, 2); vkCmdWriteTimestamp(c, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, g->queries, 0); }
  vkCmdBindPipeline(c, VK_PIPELINE_BIND_POINT_COMPUTE, g->pass.pipeline);
  vkCmdBindDescriptorSets(c, VK_PIPELINE_BIND_POINT_COMPUTE, g->pass.layout, 0, 1, &g->pass.set, 0, NULL);
  const uint32_t push[2] = { g_snes_ppu_dbg_layer_mask, rows };
  vkCmdPushConstants(c, g->pass.layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof push, push);
  vkCmdDispatch(c, GPU_PPU_WIDTH / 64, rows, 1);
  if (g->queries) vkCmdWriteTimestamp(c, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, g->queries, 1);
  VkMemoryBarrier mb = { VK_STRUCTURE_TYPE_MEMORY_BARRIER, NULL, VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_HOST_READ_BIT };
  vkCmdPipelineBarrier(c, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &mb, 0, NULL, 0, NULL);
  if (vkEndCommandBuffer(c) != VK_SUCCESS) return 0;
  VkSubmitInfo si = { VK_STRUCTURE_TYPE_SUBMIT_INFO, NULL, 0, NULL, NULL, 1, &c, 0, NULL };
  if (vkQueueSubmit(g->vk.queue, 1, &si, g->fence) != VK_SUCCESS) return 0;
  const VkResult w = vkWaitForFences(g->vk.device, 1, &g->fence, VK_TRUE, UINT64_MAX);
  vkResetFences(g->vk.device, 1, &g->fence);
  if (w != VK_SUCCESS) return 0;
  if (g->queries) {
    uint64_t ts[2];
    if (vkGetQueryPoolResults(g->vk.device, g->queries, 0, 2, sizeof ts, ts, sizeof ts[0], VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT) == VK_SUCCESS) {
      const double ms = (double)(ts[1] - ts[0]) * g->vk.timestamp_period * 1e-6;
      g->st.gpu_ms += ms;
      if (ms > g->st.gpu_ms_max) g->st.gpu_ms_max = ms;
    }
  }
  return 1;
}

int gpu_ppu_draw(GpuPpu *g, const Ppu *origin, SnesRasterImageReadLine *read, const void *ctx, unsigned rows, const uint8_t *force_sw, uint32_t *out) {
  memset(out, 0, (size_t)GPU_PPU_WIDTH * GPU_PPU_HEIGHT * 4);
  if (!g || !origin || !read || rows > GPU_PPU_HEIGHT) return 0;
  /* the whole capture first, before any output (as SnesRasterImageMaterializePrefix) */
  for (unsigned y = 0; y < rows; y++) {
    SnesRasterImageLine l;
    if (!read(ctx, y, &l) || !l.registers || !l.palette || !l.oam || !l.high_oam || !l.vram) return 0;
  }
  const double t0 = now_ms();
  /* the drawer's walk on a private copy (SnesRasterImageMaterializePrefix's setup) */
  Ppu *p = g->work;
  *p = *origin;
  p->renderBuffer = (uint8_t *)g->sw_rows; p->renderPitch = GPU_PPU_WIDTH * 4; p->renderVram = NULL;
  p->extraObjects = NULL; p->extraObjectCount = 0;
  p->hdFrame = NULL; p->hdCapture = NULL;
  p->widescreenLineEnhancer = NULL; p->widescreenLineEnhancerContext = NULL;
  memset(p->overlayRenderBuffer, 0, sizeof p->overlayRenderBuffer);
  const bool was = PpuSetPixelsRequested(true);
  ppu_drawInspectionLine(p, 0, false);
  uint32_t *lines = g->lines.map, *vram = g->vram.map, *cgram = g->cgram.map, *obj = g->obj.map;
  const void *vptr[GPU_PPU_VRAM_EPOCHS]; unsigned nv = 0;
  const void *cg_last = NULL; unsigned nc = 0, nobj = 0, ngpu = 0;
  const void *w_vram = NULL, *w_cgram = NULL, *w_oam = NULL, *w_high = NULL;
  int8_t kind[GPU_PPU_HEIGHT];       /* -2: GPU, -1: forced blank, >= 0: software (reason) */
  uint64_t upload = 0;
  for (unsigned y = 0; y < rows; y++) {
    SnesRasterImageLine l;
    read(ctx, y, &l);
    memcpy(p, l.registers, PPU_SAVESTATE_REGS_SIZE);
    if (l.palette != w_cgram) { memcpy(p->cgram, l.palette, sizeof p->cgram); w_cgram = l.palette; }
    if (l.oam != w_oam || l.high_oam != w_high) {
      memcpy(p->oam, l.oam, sizeof p->oam); memcpy(p->highOam, l.high_oam, sizeof p->highOam);
      PpuSpriteListsInvalidate(p); w_oam = l.oam; w_high = l.high_oam;
    }
    if (l.vram != w_vram) { memcpy(p->vram, l.vram, sizeof p->vram); w_vram = l.vram; }
    const int line = (int)y + 1;
    int reason = -1, blank = 0;
    unsigned ve = 0;
    if (!PpuSpanRendererEnabled()) reason = GPU_PPU_SW_RENDERER;
    else if (host_policy(p, line)) reason = GPU_PPU_SW_HOST;
    else if (force_sw && force_sw[y]) reason = GPU_PPU_SW_SPLIT;
    else if (PPU_forcedBlank(p) && span_line(p)) blank = 1;
    else if (PPU_mode(p) > 1) { reason = GPU_PPU_SW_MODE; g->st.sw_mode[PPU_mode(p)]++; }
    else if (PPU_mosaicSize(p) > 1 && (p->mosaic & (PPU_mode(p) == 0 ? 0xf : 0x7))) reason = GPU_PPU_SW_MOSAIC;
    else {
      /* the tables the line will use: recomputed (canonical) when the level changes, else the ones it holds */
      const unsigned lv = PPU_brightness(p);
      if (lv == p->lastBrightnessMult && (memcmp(p->brightnessMult, g->canon[lv], sizeof g->canon[lv]) ||
                                          memcmp(p->brightnessMultHalf, g->canon_half[lv], sizeof g->canon_half[lv]))) reason = GPU_PPU_SW_BRIGHTNESS;
      else {
        while (ve < nv && vptr[ve] != l.vram) ve++;
        if (ve == nv) {
          if (nv == GPU_PPU_VRAM_EPOCHS) reason = GPU_PPU_SW_EPOCHS;
          else { vptr[nv++] = l.vram; memcpy(vram + (size_t)ve * VRAM_WORDS, l.vram, 0x10000); upload += 0x10000; }
        }
      }
    }
    ppu_drawInspectionLine(p, line, reason >= 0);
    if (reason >= 0) { kind[y] = (int8_t)reason; g->st.sw[reason]++; g->st.lines_sw++; continue; }
    g->st.lines_gpu++;
    if (blank) { kind[y] = -1; g->st.lines_blank++; continue; }
    kind[y] = -2; ngpu++;
    if (l.palette != cg_last) { memcpy(cgram + (size_t)nc * CGRAM_WORDS, l.palette, 0x200); cg_last = l.palette; nc++; upload += 0x200; }
    uint32_t flags = LR_GPU, objrow = 0;
    if (p->lineHasSprites) {
      flags |= LR_SPRITES; objrow = nobj++;
      memcpy(obj + (size_t)objrow * OBJ_WORDS, p->objBuffer.data + kPpuLineBorder, GPU_PPU_WIDTH * 2); upload += GPU_PPU_WIDTH * 2;
    }
    pack_line(lines + (size_t)y * LR_WORDS, p, flags, ve, nc - 1, objrow, (uint32_t)line);
    upload += LR_WORDS * 4;
  }
  PpuSetPixelsRequested(was);
  for (unsigned y = 0; y < rows; y++) if (kind[y] != -2) memset(lines + (size_t)y * LR_WORDS, 0, LR_WORDS * 4);
  const double t1 = now_ms();
  g->st.walk_ms += t1 - t0;
  g->st.fields++;
  if (ngpu) {
    if (!dispatch(g, rows)) { memset(out, 0, (size_t)GPU_PPU_WIDTH * GPU_PPU_HEIGHT * 4); return 0; }
    g->st.dispatches++;
    g->st.upload_bytes += upload;
    g->st.wait_ms += now_ms() - t1;
  }
  const uint32_t *gp = g->out.map;
  for (unsigned y = 0; y < rows; y++) {
    uint32_t *dst = out + (size_t)y * GPU_PPU_WIDTH;
    if (kind[y] == -2) memcpy(dst, gp + (size_t)y * GPU_PPU_WIDTH, GPU_PPU_WIDTH * 4);
    else if (kind[y] >= 0) memcpy(dst, g->sw_rows + (size_t)y * GPU_PPU_WIDTH, GPU_PPU_WIDTH * 4);
    /* forced blank: the row stays 0 (PpuDrawWholeLine clears it) */
  }
  return 1;
}

void gpu_ppu_stats(const GpuPpu *g, GpuPpuStats *out) { if (g) *out = g->st; else memset(out, 0, sizeof *out); }

void gpu_ppu_print_stats(const GpuPpu *g, FILE *f) {
  if (!g || !f) return;
  const GpuPpuStats *s = &g->st;
  const uint64_t total = s->lines_gpu + s->lines_sw;
  fprintf(f, "gpu ppu: device %s; fields %llu (dispatched %llu)\n", g->vk.props.deviceName, (unsigned long long)s->fields, (unsigned long long)s->dispatches);
  fprintf(f, "gpu ppu: lines %llu: gpu %llu (%.2f%%; forced blank %llu), software %llu\n", (unsigned long long)total, (unsigned long long)s->lines_gpu,
          total ? 100.0 * (double)s->lines_gpu / (double)total : 0.0, (unsigned long long)s->lines_blank, (unsigned long long)s->lines_sw);
  fprintf(f, "gpu ppu: software lines by reason:");
  for (int r = 0; r < GPU_PPU_SW_COUNT; r++) if (s->sw[r]) fprintf(f, " %s %llu", gpu_ppu_reason_name(r), (unsigned long long)s->sw[r]);
  if (s->sw[GPU_PPU_SW_MODE]) {
    fprintf(f, " (modes:");
    for (int m = 0; m < 8; m++) if (s->sw_mode[m]) fprintf(f, " %d=%llu", m, (unsigned long long)s->sw_mode[m]);
    fprintf(f, ")");
  }
  fprintf(f, "%s\n", s->lines_sw ? "" : " none");
  const double d = s->dispatches ? (double)s->dispatches : 1.0, n = s->fields ? (double)s->fields : 1.0;
  fprintf(f, "gpu ppu: per dispatched field: gpu %.4f ms (max %.4f), submit-to-fence %.4f ms, upload %.1f KB; per field: CPU walk %.4f ms\n",
          s->gpu_ms / d, s->gpu_ms_max, s->wait_ms / d, (double)s->upload_bytes / d / 1024.0, s->walk_ms / n);
}
