/* RAM images and the wait-loop contract: see ram_images.h. */
#include "ram_images.h"
#include <string.h>

static RamImage s_img[RAM_IMAGE_MAX];
static int s_n;
static const uint8_t *s_mem[RCT_NSPACE];
static uint32_t s_mem_size[RCT_NSPACE];

void ram_images_set_memory(int space, const uint8_t *mem, uint32_t size) {
    if (space < 0 || space >= RCT_NSPACE) return;
    s_mem[space] = mem;
    s_mem_size[space] = size;
}

uint64_t ram_image_fnv64(const uint8_t *b, uint32_t n) {
    uint64_t h = 1469598103934665603ull;
    for (uint32_t i = 0; i < n; i++) { h ^= b[i]; h *= 1099511628211ull; }
    return h;
}

const RamImage *ram_image_register(int space, uint32_t off, const uint8_t *bytes, uint32_t len, uint64_t hash) {
    if (space < 0 || space >= RCT_NSPACE || !bytes || !len || s_n >= RAM_IMAGE_MAX) return NULL;
    for (int i = 0; i < s_n; i++)      /* the same image twice (two programs, a re-registration) is one image */
        if (s_img[i].space == space && s_img[i].off == off && s_img[i].len == len && s_img[i].hash == hash) return &s_img[i];
    const int region = rct_region_add(space, off, len);
    if (region < 0) return NULL;
    RamImage *im = &s_img[s_n];
    *im = (RamImage){ .space = (uint8_t)space, .off = off, .len = len, .hash = hash, .bytes = bytes, .region = region, .id = s_n };
    s_n++;
    return im;
}

void ram_images_reset(void) {
    s_n = 0;
    rct_reset();
}
int ram_image_count(void) { return s_n; }
const RamImage *ram_image_get(int id) { return id >= 0 && id < s_n ? &s_img[id] : NULL; }

uint32_t ram_region_gen(const RamImage *image) { return image ? rct_region_gen(image->region) : 0; }

int ram_image_valid(const RamImage *image) {
    RamImage *im = (RamImage *)image;
    const uint32_t gen = rct_region_gen(im->region);
    if (__builtin_expect(gen == im->gen_ok && im->gen_ok != 0, 1)) return 1;
    if (im->checked_bad && gen == im->gen_bad) return 0;       /* already compared at this generation */
    const uint8_t *live = s_mem[im->space];
    if (!live || im->off + im->len > s_mem_size[im->space]) return 0;
    if (!memcmp(live + im->off, im->bytes, im->len)) { im->gen_ok = gen; im->checked_bad = 0; return 1; }
    im->checked_bad = 1; im->gen_bad = gen; im->gen_ok = 0;
    return 0;
}

const RamImage *ram_image_at(int space, uint32_t addr) {
    for (int i = 0; i < s_n; i++) {
        const RamImage *im = &s_img[i];
        if (im->space == space && addr >= im->off && addr - im->off < im->len && ram_image_valid(im)) return im;
    }
    return NULL;
}

const RamImage *ram_image_find_base(int space, uint32_t off) {
    for (int i = 0; i < s_n; i++) {
        const RamImage *im = &s_img[i];
        if (im->space == space && im->off == off && ram_image_valid(im)) return im;
    }
    return NULL;
}

const RamImage *ram_image_at_pc24(uint32_t pc24) {
    const uint8_t bank = (uint8_t)(pc24 >> 16);
    const uint16_t lo = (uint16_t)pc24;
    if (bank == 0x7E) return ram_image_at(RCT_WRAM, lo);
    if (bank == 0x7F) return ram_image_at(RCT_WRAM, 0x10000u + lo);
    if ((bank < 0x40 || (bank >= 0x80 && bank < 0xC0)) && lo < 0x2000) return ram_image_at(RCT_WRAM, lo);
    return NULL;
}
