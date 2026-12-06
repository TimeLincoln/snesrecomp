"""SNESRECOMP_HOST_FRAME_DUMP: dumps at host frames through the real headless_tas.c, with a stub machine (no SDL, no ROM)."""

import os
from pathlib import Path
import shutil
import subprocess

import pytest

SRC = Path(__file__).resolve().parents[1] / "runner/src"

DRIVER = r'''
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "common_cpu_infra.h"
#include "desktop/headless_tas.h"
#include "desktop/headless_capture.h"
#include "snes/cart.h"
#include "snes/sa1.h"
#include "snes/ppu.h"

uint8_t g_ram[0x20000];
uint8_t *g_sram;
int g_sram_size;
Snes *g_snes;
uint8_t *sa1_cpu_memory_ptr(Sa1 *s, uint8_t b, uint16_t a) { (void)s; (void)b; (void)a; return NULL; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
void rtl_sync_apu_to_cpu_locked(void) {}
bool RtlSaveSnapshot(const char *f) { (void)f; return false; }
void RtlSetPadConnected(int slot, int connected) { (void)slot; (void)connected; }

int main(int argc, char **argv) {
  (void)argc; (void)argv;
  static Snes snes;
  g_snes = &snes;
  static Cart cart;
  snes.cart = &cart;
  snes.apu = calloc(1, sizeof(Apu));
  snes.ppu = calloc(1, sizeof(Ppu));
  g_sram_size = 0x2000;
  g_sram = calloc(1, g_sram_size);
  for (uint32_t frame = 1; frame <= 20; frame++) {
    HeadlessTas_BeforeFrame(frame);          /* what the runner calls before running host frame `frame` */
    g_ram[0x100] = (uint8_t)frame;           /* the frame's work */
    g_sram[0] = (uint8_t)(frame + 1);
    snes.apu->ram[9] = (uint8_t)(frame + 2);
    snes.ppu->cgram[0] = (uint16_t)(frame * 3);
    snes.ppu->vram[5] = (uint16_t)frame;
  }
  puts("RAN TO THE END");
  return 0;
}
'''


@pytest.fixture(scope="module")
def driver(tmp_path_factory):
    cc = os.environ.get("CC") or shutil.which("gcc")
    if not cc:
        pytest.skip("C compiler unavailable")
    root = tmp_path_factory.mktemp("host-frame-dump")
    (root / "driver.c").write_text(DRIVER, encoding="utf-8")
    exe = root / "driver.exe"
    r = subprocess.run(
        [cc, "-std=gnu11", "-I", str(SRC), "-I", str(SRC / "snes"), str(root / "driver.c"),
         str(SRC / "desktop/headless_tas.c"), str(SRC / "desktop/headless_capture.c"), "-o", str(exe)],
        capture_output=True, text=True)
    if r.returncode != 0:
        pytest.skip("stub link failed: " + r.stderr[-800:])
    return exe


def run(driver, tmp_path, **env):
    e = {k: v for k, v in os.environ.items() if not k.startswith("SNESRECOMP_")}
    e.update(env)
    return subprocess.run([str(driver)], capture_output=True, text=True, env=e, cwd=tmp_path)


def test_unset_does_nothing(driver, tmp_path):
    r = run(driver, tmp_path, SNESRECOMP_HOST_FRAME_DUMP_DIR=str(tmp_path / "d"))
    assert r.returncode == 0 and "RAN TO THE END" in r.stdout
    assert not (tmp_path / "d").exists()


def test_dumps_after_the_listed_host_frames_and_exits(driver, tmp_path):
    out = tmp_path / "d"
    out.mkdir()
    r = run(driver, tmp_path, SNESRECOMP_HOST_FRAME_DUMP="3,7", SNESRECOMP_HOST_FRAME_DUMP_DIR=str(out))
    assert r.returncode == 0 and "RAN TO THE END" not in r.stdout
    assert "exit after host frame 7" in r.stderr
    names = sorted(p.name for p in out.iterdir())
    for kind in ("wram", "sram", "aram", "vram", "cgram", "oam", "ppu"):
        assert "%s_000003.bin" % kind in names and "%s_000007.bin" % kind in names
    assert not any("000004" in n for n in names)
    assert (out / "wram_000003.bin").read_bytes()[0x100] == 3     # state at the end of host frame 3
    assert (out / "wram_000007.bin").read_bytes()[0x100] == 7
    assert (out / "aram_000007.bin").read_bytes()[9] == 9
    assert (out / "sram_000007.bin").read_bytes()[0] == 8
    assert (out / "cgram_000007.bin").read_bytes()[:2] == bytes([21, 0])
    assert (out / "vram_000003.bin").read_bytes()[10:12] == bytes([3, 0])


def test_missing_dir_variable_is_reported_not_fatal(driver, tmp_path):
    r = run(driver, tmp_path, SNESRECOMP_HOST_FRAME_DUMP="3")
    assert r.returncode == 0 and "SNESRECOMP_HOST_FRAME_DUMP_DIR is not set" in r.stderr
