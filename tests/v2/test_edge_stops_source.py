"""Source-level guards for the in-place edge stops (refresh stop, IRQ entry, frame records): one definition each."""
import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
DRIVER = (REPO / "runner/src/beam_frame_driver.c").read_text(encoding="utf-8")
BRIDGE = (REPO / "runner/src/snes/interp_bridge.c").read_text(encoding="utf-8")


def _body(source, signature):
    start = source.index(signature)
    brace = source.index("{", start)
    depth, end = 1, brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def test_interrupt_entry_is_one_function_for_the_field_loop_and_the_edge():
    # The entry (vector, cycle charges, PC/P push, refresh charge, event lines, host hooks) is written once.
    assert "cpu_push_interrupt_frame_at" not in _body(DRIVER, "static void take_interrupt(uint64_t frame_end, bool nmi)")
    assert "cpu_push_interrupt_frame_at" not in _body(
        DRIVER, "static int edge_irq_inplace(uint32_t edge_pc24, uint64_t *next_deadline, uint32_t *redirect_pc24) {")
    enter = _body(DRIVER, "static uint32_t interrupt_enter(bool nmi)")
    assert "cpu_push_interrupt_frame_at(&g_cpu, s_resume_pc)" in enter
    assert "cpu_interrupt_entry_clocks" in enter and "cpu_interrupt_entry_cycles" in enter
    assert "interrupt_enter(nmi)" in _body(DRIVER, "static void take_interrupt(uint64_t frame_end, bool nmi)")
    assert "interrupt_enter(false)" in _body(DRIVER, "static int edge_irq_inplace(uint32_t edge_pc24, uint64_t *next_deadline, uint32_t *redirect_pc24) {")


def test_in_place_stops_are_default_on_and_only_from_refresh_slices():
    for name, env in (("refresh_inplace_enabled", "SNESRECOMP_REFRESH_STOP_INPLACE"),
                      ("edge_irq_enabled", "SNESRECOMP_EDGE_IRQ")):
        body = _body(DRIVER, f"static int {name}(void) {{")
        assert env in body and "on = -1" in body and "on = !(e && e[0] == '0')" in body   # unset = on, =0 = off
    for fn in ("static bool refresh_stop_inplace(uint64_t *next_deadline) {", "static int edge_irq_inplace(uint32_t edge_pc24, uint64_t *next_deadline, uint32_t *redirect_pc24) {"):
        body = _body(DRIVER, fn)
        assert "s_deadline >= s_hard_deadline" in body     # a hard stop (field end, single step, handler slice) unwinds
        assert "slice_end" in body and "s_wai_halted" in body
    # the bridge never asks while the interpreter's multiply/divide is running
    assert "!g_snes->aluCtr && g_cpu_aot_edge_pc24" in BRIDGE


def test_diverted_handler_unwinds_to_its_return_pc_without_a_frame_record():
    body = _body(BRIDGE, "RecompReturn interp_bridge_lle_yield_unwind(CpuState *cpu, uint32 resume_pc24)")
    assert "if (s_edge_redirect_valid)" in body and "resume_pc24 = s_edge_redirect_pc24" in body
    assert "s_aot_captured = 1" in body


def test_frame_records_have_an_off_switch_and_the_probe_stays_on():
    assert re.search(r'SNESRECOMP_AOT_RECORDS', BRIDGE)
    cap = _body(BRIDGE, "static void aot_resume_capture(")
    assert "aot_records_on()" in cap
    tail = _body(BRIDGE, "static void aot_resume_capture_tail(")
    assert "aot_records_on()" in tail


def test_edge_irq_yields_at_the_field_end_like_the_unwind():
    # After the nested handler the field loop runs no further slice once the clock is at the end of the CPU half; the owner
    # must yield at the edge too, or the field ends one instruction later than in the unwind (APU guest clock, saved states).
    body = _body(DRIVER, "static int edge_irq_inplace(uint32_t edge_pc24, uint64_t *next_deadline, uint32_t *redirect_pc24) {")
    assert "field_over = s_slice_cpu_end && g_cpu.master_cycles >= s_slice_cpu_end" in body
    assert "&& !field_over" in body
