"""The analyzer's additive `--decode-graph FILE` output (user decision, frontend.md Q1 (a)): the exact per-instruction decode of every
manifest node, so the front end has one decoder. Additive: the manifest's bytes are the same with and without the flag. The graph agrees
with the manifest: one node per manifest node, and for each its instruction count and pc range. Synthetic inputs only."""
import json
import os

import pytest

import synth

pytestmark = pytest.mark.skipif(synth.analyzer_path() is None, reason="needs the analyzer binary")

H = "bdab16dd8ea128b2"


def _program():
    # $8000 RESET: SEI; CLC; XCE; REP #$30; LDA #$1234; JSR $8020; JSL $7E2000; BRA $8002 (back to XCE: E unknown there)
    reset = bytes([0x78, 0x18, 0xFB, 0xC2, 0x30, 0xA9, 0x34, 0x12, 0x20, 0x20, 0x80, 0x22, 0x00, 0x20, 0x7E, 0x80, 0xF1])
    # $8020: SEP #$20; LDA $10; BNE $8028; STA $4200; REP #$20; RTS
    sub = bytes([0xE2, 0x20, 0xA5, 0x10, 0xD0, 0x03, 0x8D, 0x00, 0x42, 0xC2, 0x20, 0x60])
    nmi = bytes([0x40])                                          # RTI
    return synth.lorom({0x8000: reset, 0x8020: sub, 0x8040: nmi}, nmi=0x8040)


def _run(tmp, name, args):
    files = {"ram_images.cfg": f"ram_routine wram:7E2000 M0X0 {H} a901851060eaea entries=7E2000:M0X0,7E2004:M0X0\n"}
    man = synth.analyze(os.path.join(str(tmp), name), _program(), files=files, args=args)
    with open(os.path.join(str(tmp), name, "an", "m.json"), "rb") as fh:
        return man, fh.read()


def test_manifest_bytes_unchanged_and_graph_matches(tmp_path):
    g = str(tmp_path / "graph.json")
    man_a, bytes_a = _run(tmp_path, "plain", [])
    man_b, bytes_b = _run(tmp_path, "graph", ["--decode-graph", g])
    assert bytes_a == bytes_b                                     # format-3 bytes unchanged by the flag
    assert os.path.isfile(g), "no decode graph written"
    graph = json.load(open(g))
    assert graph["format_version"] == 1
    assert set(graph["nodes"]) == set(man_a["nodes"]) and len(man_a["nodes"]) >= 4
    for k, node in man_a["nodes"].items():
        insns = graph["nodes"][k]["insns"]
        assert len(insns) == node["instruction_count"], k
        if insns:
            assert min(i["pc24"] for i in insns) == node["min_pc24"] and max(i["pc24"] for i in insns) == node["max_pc24"], k
        for i in insns:
            assert len(bytes.fromhex(i["bytes"])) == i["length"] and bytes.fromhex(i["bytes"])[0] == i["opcode"]
    # a WRAM image's bytes come through its reloc region
    ram = graph["nodes"]["7E2000:M0X0"]["insns"]
    assert [i["bytes"] for i in ram if i["pc24"] == 0x7E2000] == ["a90185"]   # LDA #$8501 with a 16-bit A


def test_without_the_flag_no_graph_is_written(tmp_path):
    _run(tmp_path, "plain", [])
    assert not any(n.endswith("graph.json") for n in os.listdir(tmp_path / "plain" / "an"))
