/* cost_devices: the cost-table headers of the devices other than the S-CPU (neutral). Each device names the per-engine tables that carry its step cost today (shapes/ directory: one table
 * per reference); a device whose cost has no segment rows yet lists its carrier tables here, and the completeness test requires every device to name one of the three
 * states (segment rows, shape tables, none). Segment rows for these devices come with their device-CPU steps (designs/device-cpu-unify.md). */
#ifndef SNES_COST_DEVICES_H
#define SNES_COST_DEVICES_H
#include "dev_spec.h"
#define EM_COST_TABLES(dev_, id_, tables_) { (dev_), EM_COST_SHAPE_TABLES, (id_), NULL, 0, (tables_) }
static const EmCostSpec cost_dma_spec = EM_COST_TABLES(EM_DEV_DMA, "dma", "scpu.dma (DmaShape rows: set-up, channel, byte slot, alignment, tail), scpu.halt (halt lengths and positions)");
static const EmCostSpec cost_refresh_spec = EM_COST_TABLES(EM_DEV_REFRESH, "refresh", "scpu.halt (the refresh role: length and position in the line)");
static const EmCostSpec cost_ppu_spec = { EM_DEV_PPU, EM_COST_NONE, "ppu", NULL, 0, "the PPU runs on the master clock: it has no step cost of its own" };
static const EmCostSpec cost_apu_spec = EM_COST_TABLES(EM_DEV_APU, "apu", "apu.events (clock ratio, port points), spc steps (the instruction step table)");
static const EmCostSpec cost_sa1_spec = EM_COST_TABLES(EM_DEV_SA1, "sa1", "sa1.insn (instruction shapes), sa1.dma, sa1 timing events");
static const EmCostSpec cost_gsu_spec = EM_COST_TABLES(EM_DEV_SFX, "gsu", "gsu_cost.h (step length per kind of step and clock select, the processor's clock ratio against the master clock)");
static const EmCostSpec cost_cx4_spec = EM_COST_TABLES(EM_DEV_CX4, "cx4", "cx4_cost.h (step length per kind of step, the processor's clock ratio against the master clock)");
static const EmCostSpec cost_dsp1_spec = EM_COST_TABLES(EM_DEV_DSP1, "dsp1", "dsp1_cost.h (step length per kind of step, the processor's clock ratio against the master clock)");
static const EmCostSpec cost_sdd1_spec = EM_COST_TABLES(EM_DEV_SDD1, "sdd1", "sdd1_cost.h (step length per kind of operation: a register access, the decompressor's start, one decompressed byte)");
static const EmCostSpec cost_msu1_spec = EM_COST_TABLES(EM_DEV_MSU1, "msu1", "msu1_cost.h (step length per kind of step: a register access, a tick of the audio stream, the chip's clock ratio against the master clock)");
static const EmCostSpec cost_fx3_spec = EM_COST_TABLES(EM_DEV_FX3, "fx3", "fx3 (instruction shapes, units of a quarter master clock), fx3 events");
static const EmCostSpec cost_port_spec = EM_COST_TABLES(EM_DEV_PORT, "port", "scpu.joy (the S-CPU joy row: the auto-joypad read's start, its edges, one latch or clock per edge, and the busy flag's length)");
#endif
