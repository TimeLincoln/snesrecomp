/* RAM images and the wait-loop contract: see ram_images.h. */
#include "ram_images.h"
#include "cpu_state.h"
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

/* ---- The program's image table (generated g_ram_images[]): which compiled bodies the live RAM still matches ----
 * An image with entries (entry_count > 0) has compiled bodies; an overlay that was not compiled has none and stays interpreted.
 * ram_image_pc_state() is what the dispatch and the resume lookup ask for a $7E/$7F pc (or its $0000-$1FFF mirror): 1 when a compiled
 * image covers it and its live bytes equal the image's (one generation compare), 0 otherwise (the interpreter runs the live bytes),
 * -1 when no program table is loaded (older trees: the caller keeps its own guard). */
static const RamImage *s_prog[RAM_IMAGE_MAX];   /* compiled images of the loaded program, by offset */
static int s_prog_n;
static int s_prog_loaded;

void ram_images_use_program(const RamImageDesc *d, unsigned n) {
    ram_images_reset();
    s_prog_n = 0;
    s_prog_loaded = 0;
    for (unsigned i = 0; d && i < n; i++) {
        if (d[i].space != RCT_WRAM || !d[i].bytes || !d[i].len) continue;     /* I-RAM/BW-RAM images: SA-1 step */
        const RamImage *im = ram_image_register(d[i].space, d[i].off, d[i].bytes, d[i].len, d[i].hash);
        if (!im) continue;
        s_prog_loaded = 1;
        if (d[i].entry_count && s_prog_n < RAM_IMAGE_MAX) {
            int at = s_prog_n++;
            while (at > 0 && s_prog[at - 1]->off > im->off) { s_prog[at] = s_prog[at - 1]; at--; }
            s_prog[at] = im;
        }
    }
}

/* $7E:xxxx, $7F:xxxx and the $0000-$1FFF mirror of $7E in the other banks -> flat WRAM offset, or -1 */
static int64_t wram_flat(uint32_t pc24) {
    const uint8_t bank = (uint8_t)(pc24 >> 16);
    const uint16_t lo = (uint16_t)pc24;
    if (bank == 0x7E) return lo;
    if (bank == 0x7F) return 0x10000 + (int64_t)lo;
    if ((bank < 0x40 || (bank >= 0x80 && bank < 0xC0)) && lo < 0x2000) return lo;
    return -1;
}

int ram_image_pc_state(uint32_t pc24) {
    if (!s_prog_loaded) return -1;
    const int64_t off = wram_flat(pc24 & 0xFFFFFFu);
    if (off < 0) return -1;
    int lo = 0, hi = s_prog_n;
    while (lo < hi) {                               /* last image whose base <= off */
        const int mid = lo + (hi - lo) / 2;
        if (s_prog[mid]->off <= (uint32_t)off) lo = mid + 1; else hi = mid;
    }
    if (!lo) return 0;
    const RamImage *im = s_prog[lo - 1];
    return (uint32_t)off - im->off < im->len && ram_image_valid(im);
}
