"""The analyzer's inputs from the capture loop (designs/core-capture.md G4, G5, G8; tools/newcore_capture.py): RAM images on a 4 MiB LoROM
(placed outside every ROM bank), an image run at a WRAM mirror bank (exec=<bank>), every cfg force_lle ignored on request (listed in the
manifest), and --roots-file / --root given in the `--flag=value` form. Synthetic ROMs only (tests/newcore/synth.py); the real analyzer runs."""
import json
import os

import pytest

import synth

pytestmark = pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary")

RTL, NOP = 0x6B, 0xEA
# reset: SEI; JSL $7F8000; BRA * (the RAM routine is reached only through RAM, the analyzer sees it through the image)
MAIN = {0x8000: bytes([0x78, 0x22, 0x00, 0x80, 0x7F, 0x80, 0xFE]), 0x8020: bytes([0xE8, 0x60])}
IMAGE = bytes([0xA9, 0x01, 0x8D, 0x00, 0x02, RTL])


def fnv(b: bytes) -> int:
    h = 0xCBF29CE484222325
    for x in b:
        h = ((h ^ x) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


def line(base: int, data: bytes, entries: str, extra: str = "") -> str:
    return f"ram_routine wram:{base:06X} M1X1 {fnv(data):016x} {data.hex()} entries={entries}{extra}\n"


def pcs(graph: dict) -> dict:
    return {i["pc24"]: i for n in graph["nodes"].values() for i in n["insns"]}


def test_ram_image_on_a_4mib_lorom(tmp_path):
    """A 4 MiB LoROM: the image is placed past the ROM without a synthetic ROM bank (no 'exceeds LoROM range'), decoded with its bytes."""
    small = synth.lorom(MAIN)
    rom = bytearray(0x400000)
    rom[:0x8000] = small
    rom[0x7FD7] = 0x0C
    man, graph = synth.analyze_with_graph(tmp_path, bytes(rom), files={"ram_images.cfg": line(0x7F8000, IMAGE, "7F8000:M1X1")})
    got = pcs(graph)
    assert 0x7F8000 in got and got[0x7F8000]["bytes"] == "a901"
    assert got[0x7F8005]["bytes"] == "6b"


def test_ram_image_at_a_mirror_bank(tmp_path):
    """exec=00: the image (WRAM $7E:0100) runs at $00:0100; its code is decoded at the execution address, the entries given there."""
    man, graph = synth.analyze_with_graph(tmp_path, synth.lorom(MAIN), files={"ram_images.cfg": line(0x7E0100, IMAGE, "000100:M1X1", " exec=00")})
    got = pcs(graph)
    assert 0x000100 in got and got[0x000102]["bytes"] == "8d0002"
    assert not any(0x7E0100 <= p < 0x7E0106 for p in got)
    assert {"pc24": 0x000100, "m": 1, "x": 1} in [{k: r[k] for k in ("pc24", "m", "x")} for r in man["roots"]]


def test_exec_bank_must_mirror_the_image(tmp_path):
    """exec names a bank where the image's WRAM bytes appear: a system bank only for the first 8 KiB of bank $7E."""
    with pytest.raises(Exception):
        synth.analyze_with_graph(tmp_path, synth.lorom(MAIN), files={"ram_images.cfg": line(0x7E3000, IMAGE, "7E3000:M1X1", " exec=00")})


def test_ignore_cfg_force_lle_lists_each(tmp_path):
    """--ignore-cfg-force-lle: every cfg force_lle is dropped (the code analyzed like any other) and listed in the manifest."""
    code = {0x8000: bytes([0x78, 0x20, 0x20, 0x80, 0x80, 0xFE]), 0x8020: bytes([0xE8, 0x60])}
    man = synth.analyze(tmp_path, synth.lorom(code), bank00="force_lle 008020\n", args=["--vector-entries"])
    assert "force_lle_ignored" not in man and all(n["disposition"] == "lle_only" for k, n in man["nodes"].items() if k.startswith("008020:"))
    man = synth.analyze(tmp_path, synth.lorom(code), bank00="force_lle 008020\n", args=["--vector-entries", "--ignore-cfg-force-lle"])
    assert man["force_lle_ignored"] == [0x8020]
    node = [n for k, n in man["nodes"].items() if k.startswith("008020:")]
    assert node and all(n["disposition"] != "lle_only" for n in node)


def test_flag_value_form(tmp_path):
    """--roots-file=PATH and --root=PC24:M:X are the same as their two-argument forms (they were ignored without an error)."""
    code = {0x8000: bytes([0x78, 0x80, 0xFE]), 0x8040: bytes([0xE8, 0x60]), 0x8050: bytes([0xC8, 0x60])}
    roots = os.path.join(str(tmp_path), "roots.txt")
    with open(roots, "w") as fh:
        fh.write("008040:1:1\n")
    man = synth.analyze(tmp_path, synth.lorom(code), args=[f"--roots-file={roots}", "--root=008050:1:1"])
    keys = {(r["pc24"], r["m"], r["x"]) for r in man["roots"]}
    assert (0x8040, 1, 1) in keys and (0x8050, 1, 1) in keys



def test_rom_addresses_past_the_end_never_reach_an_image(tmp_path):
    """Images sit at a file offset no ROM map produces (16 MiB and up): a call to a bank past the ROM's end ($01:8000 of a 32 KiB LoROM, file
    offset $8000 = the ROM's size) is not decoded from the image's bytes, by the decoder or by the dispatch-helper classifier."""
    # reset: SEI; JSL $018000 (past the end); JSL $7F8000; BRA *. The image reads as a stack-argument dispatch helper if decoded at $01:8000.
    main = {0x8000: bytes([0x78, 0x22, 0x00, 0x80, 0x01, 0x22, 0x00, 0x80, 0x7F, 0x80, 0xFE])}
    helper = bytes([0x68, 0x85, 0x00, 0x68, 0x85, 0x01, 0x6B])                    # PLA; STA $00; PLA; STA $01; RTL
    man, graph = synth.analyze_with_graph(tmp_path, synth.lorom(main), files={"ram_images.cfg": line(0x7F8000, helper, "7F8000:M1X1")})
    got = pcs(graph)
    assert 0x7F8000 in got and got[0x7F8000]["bytes"] == "68"
    assert not any(0x018000 <= p < 0x018010 for p in got)
    assert not any(k.startswith("018000") for k in man["nodes"])


def test_images_do_not_change_the_map(tmp_path):
    """A 4 MiB LoROM with an image: the map is the ROM's own (LoROM), not the one its length plus the images would suggest (S-DD1
    ExLoROM above 4 MiB, where $C0-$FF:0000-$7FFF is ROM). A call to $C1:4E2C (open bus on LoROM) is not decoded."""
    main = {0x8000: bytes([0x78, 0x22, 0x2C, 0x4E, 0xC1, 0x22, 0x00, 0x80, 0x7F, 0x80, 0xFE])}
    rom = bytearray(0x400000)
    rom[:0x8000] = synth.lorom(main)
    rom[0x7FD7] = 0x0C
    man, graph = synth.analyze_with_graph(tmp_path, bytes(rom), files={"ram_images.cfg": line(0x7F8000, IMAGE, "7F8000:M1X1")})
    got = pcs(graph)
    assert 0x7F8000 in got
    assert not any(0xC14E2C <= p < 0xC14E40 for p in got)

