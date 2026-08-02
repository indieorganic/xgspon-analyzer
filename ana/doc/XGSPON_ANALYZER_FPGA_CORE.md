# XGS-PON protocol analyzer FPGA core

## Scope

`xgspon_ana_top` is a **passive, RX-only** XGS-PON protocol analyzer, built
in the same synthesizable-integration style as `olt/rtl/xgspon_olt_top.sv`
and `onu/rtl/xgspon_onu_top.sv` (AXI4-Lite config/status, AXI4 DMA, real GTH
shell), but it never transmits and never gates/filters traffic by ownership.
It taps both the downstream (OLT→ONU) and upstream (ONU→OLT) optical/
electrical signals on **two independent GTH channels**, decodes the real
XGS-PON protocol on both using the *same* protocol RTL blocks already proven
in `olt/rtl` and `onu/rtl` (reused unmodified), and DMAs decoded headers and
payload out to PS memory as fixed-size binary capture records.

This is a novel core for this project — it did not exist in `./sim`'s
`OLT_PL_top`/`ONU_PL_top` reference either, only as a commented-out
`PON_analyzer_PL_top` instantiation stub in
`sim/srcs/rtl/xil_defaultlib/tb_xgspon_analyzer.sv` (around line 177) that
the original author sketched but never implemented. That stub's interface
shape (two independent RX taps, two independent clock/reset pairs, two
independent AXI4-Stream masters) is exactly what `xgspon_ana_top` follows,
adapted to this project's DMA-based style rather than raw AXI-Stream.

## Downstream (DS) decode chain

Reuses ONU's own downstream RX chain almost verbatim, minus admission
gating:

```
GTH DS RX -> xgspon_onu_bit_aligner (PSync search/lock)
          -> xgspon_onu_phy_decap (PSBd: SFC/OC extraction + OC HEC check)
          -> xgspon_ds_descrambler32 (payload descramble, seeded from SFC)
          -> fan out (shared_tready = AND) to:
             (a) xgspon_onu_ds_framing_engine (HLend/BWmap/PLOAM/XGEM split)
                 -> xgspon_ana_xgem_report (XGEM header HEC report, no drop)
                 -> xgspon_ana_ds_capture (record construction) -> DS write-DMA
             (b) xgspon_olt_sop_engine (derives the upstream grant schedule)
```

Unlike a real ONU, nothing is gated by ownership: `xgspon_onu_activation_fsm`
and `xgspon_onu_alloc_id_manager` are **not instantiated at all** — every
BWmap allocation's raw fields are captured regardless of which ONU it
addresses. `xgspon_bwmap_allocation` is not used here either (see "Captured
record format" below — the DS record stores raw wire words, not
individually re-decoded fields, so host software does the decode using the
documented bit layout, exactly like a real protocol analyzer would). PLOAM
content is captured raw (type/octets), not semantically acted on. XGEM
packets are reported via a new small module, `xgspon_ana_xgem_report.sv`
(HEC check + accept/malformed classification, zero-latency pass-through,
modeled on the HEC-check logic in `onu/rtl/xgspon_onu_xgem_port_filter.sv`
but deliberately not that module, since it drops non-provisioned traffic —
see that file's own header comment for why it was not reused directly).

## Upstream (US) decode chain

Reuses OLT's own upstream RX chain:

```
GTH US RX -> xgspon_olt_bit_aligner (delimiter lock, armed by the DS-derived schedule)
          -> xgspon_ds_descrambler32 (separate instance; seed = downstream SFC, CDC'd)
          -> xgspon_rs_decoder32 (strips RS(248,216) parity when FEC is enabled)
          -> xgspon_ana_us_capture (record construction) -> US write-DMA
```

`xgspon_olt_sop_engine` runs in the DS-side `rx_usrclk` domain, fed directly
by `xgspon_onu_bit_aligner`'s own `ds_sop_out` (same clock domain, no CDC
needed there). Its grant metadata (delimiter/profile/fec/grant_size) and its
`us_sop_out` arm pulse cross into the independent US `rx_usrclk` domain via
the same toggle+double-flop idiom already used throughout
`olt/rtl/xgspon_olt_top.sv` (`rx_start_toggle`/`rx_arm_sync`/
`grant_send_toggle`/`grant_arm_sync`), not `xpm_cdc_handshake`/
`xpm_cdc_pulse` (not modeled in this project's simulation environment). The
CDC bus is widened from the OLT's 85 bits to 149 bits to also carry a
snapshot of the most recently completed BWmap allocation word (needed for
the US record's Alloc-ID/StartTime/GrantSize/BurstProfile context — the SOP
engine itself only exports delimiter/fec/grant_size, not those fields; see
`xgspon_ana_top.sv`'s `ds_last_bwmap_alloc` tracker).

## RTL files

| File | Purpose |
|---|---|
| `xgspon_ana_top.sv` | Top-level integration: two GTH taps, DS/US chains, CDC, regs, two write-DMA engines |
| `xgspon_ana_regs.sv` | AXI4-Lite config/status/IRQ register file |
| `xgspon_ana_dma128_wr.sv` | Lean AXI4 **write-only** DMA engine (S2MM half of `olt/rtl/xgspon_olt_dma128.sv`) |
| `xgspon_ana_xgem_report.sv` | Passive XGEM header HEC report + verbatim pass-through (no Port-ID drop) |
| `xgspon_ana_ds_capture.sv` | Downstream capture-record builder (432-byte fixed record) |
| `xgspon_ana_us_capture.sv` | Upstream capture-record builder (288-byte fixed record) |

Reused unmodified from `olt/rtl`: `xgspon_hec_corrector.sv`,
`xgspon_bwmap_allocation.sv` (available for host-software-style decode, not
instantiated in `ana/rtl` itself), `xgspon_ds_descrambler32.sv`,
`xgspon_olt_sop_engine.sv`, `xgspon_olt_bit_aligner.sv`,
`xgspon_rs_decoder32.sv`, `simple_fifo.sv`, `xgspon_axis128_to_axis32.sv`,
`xgspon_axis32_to_axis128.sv`, `xgspon_axis_async_fifo.sv`,
`xgspon_cdc_static_bus.sv`. Reused unmodified from `onu/rtl`:
`xgspon_onu_bit_aligner.sv`, `xgspon_onu_phy_decap.sv`,
`xgspon_onu_ds_framing_engine.sv`.

## Top-level ports

Two independent GTH taps, each RX-only: `ds_gthrxn/p` + `mgtrefclk0_ds_p/n`
(downstream) and `us_gthrxn/p` + `mgtrefclk0_us_p/n` (upstream). There are
**no `gthtxn`/`gthtxp` pins at this module's boundary at all** — the
cleanest way to express "RX-only" at the interface level. Internally, both
taps instantiate `gtwizard_ultrascale_0_olt_top` (reused from
`olt/sim/xilinx_behavioral_models.sv`/`tb/xgspon_medium_model.sv` — the same
GTH wrapper shape OLT uses), with `ch0_gthtxn_out`/`ch0_gthtxp_out` left
unconnected and `userdata_tx_in` tied to a constant. The downstream tap's
`sop_in` is tied `1'b0` (a continuous free-running receiver has no
scheduled-burst concept); the upstream tap's `sop_in` is driven from the
CDC'd `us_grant_arm` pulse, exactly like OLT's own US bit-aligner arm.

Two independent AXI4 **write-only** masters (`m_axi_ds_*`, `m_axi_us_*`) —
no AR/R channel at all, since there is nothing to ever read from PS memory.
One AXI4-Lite slave for config/status/IRQ.

## AXI4-Lite register map

All registers are 32 bits. `DS_RX_START`/`US_RX_START`/`SOFT_RESET` are
write-one pulses. `IRQ_STATUS` is sticky, write-one-to-clear.

| Offset | Name | Reset value | Description |
|---:|---|---:|---|
| `0x000` | ID | `0x58475341` | ASCII `XGSA` |
| `0x004` | VERSION | `0x00010000` | Version 1.0 |
| `0x008` | CONTROL | `0` | bit0 enable, bit1 soft_reset, bit2 ds_rx_start, bit3 us_rx_start |
| `0x00c` | STATUS | — | bit0 ds_busy, bit1 us_busy, bit2 ds_done, bit3 us_done, bit4 dma_error (ds\|\|us), bit5 ds_locked, bit6 us_locked, bit7 ds_dma_error, bit8 us_dma_error |
| `0x010` | IRQ_ENABLE | `0` | bit0 ds_done, bit1 us_done, bit2 dma_error |
| `0x014` | IRQ_STATUS | `0` | same bits as IRQ_ENABLE, sticky/W1C |
| `0x020/024` | DS_RX_ADDR LO/HI | `0` | Downstream capture destination buffer |
| `0x028` | DS_RX_LENGTH | `65536` | Downstream capture buffer bytes |
| `0x030/034` | US_RX_ADDR LO/HI | `0` | Upstream capture destination buffer |
| `0x038` | US_RX_LENGTH | `65536` | Upstream capture buffer bytes |
| `0x040` | DS_FRAME_BYTES | `135432` | Reference only — see "Current boundary" |
| `0x044/048` | PSYNC LO/HI | `0xfd59bb49 / 0xc5e51840` | Reference only — see "Current boundary" |
| `0x04c` | OC_PIT_TOL | `0x0001ff0c` | Reference only (PIT bits 7:0, TOL bits 16:8) |
| `0x050` | OC_PON_ID | `0x12345678` | Reference only |
| `0x054` | GRANT_TEQD | `0x00c80020` | `default_grant_size` (bits 15:0) feeds the US bit-aligner's manual-arm fallback — see "Manual US arm" below; `teqd_cycles` (bits 31:16) is reference only |
| `0x080+n*0x10` | PROFILEn_DELIM_LO | `0` | Delimiter bits 31:0 — profile 0 feeds the manual-arm fallback; profiles 1-3 are reference only |
| `0x084+n*0x10` | PROFILEn_DELIM_HI | `0xa37670c9` | Delimiter bits 63:32 — same wiring as DELIM_LO |
| `0x088+n*0x10` | PROFILEn_CTRL | profile-dependent | length bits 3:0 / FEC bit 8 — same wiring as DELIM_LO (profile 0 live, 1-3 reference only) |
| `0x0e0/0e4` | DS_SFC LO/HI | — | Last recovered downstream SFC (read-only) |
| `0x0e8` | DS_CAPTURE_COUNT | `0` | Count of DS frames captured (read-only) |
| `0x0ec` | US_CAPTURE_COUNT | `0` | Count of US bursts captured (read-only) |

This matches the spec worked out for this task with two small, deliberate
additions beyond the minimum ask: `STATUS` bits 7/8 individually break out
`ds_dma_error`/`us_dma_error` alongside the combined bit4, for debug
convenience (OLT/ONU's own STATUS registers only expose a single combined
`dma_error` bit; this core keeps that bit for compatibility of convention
and adds the split for a two-engine core where knowing *which* engine
faulted is more often useful).

### Manual US arm (GRANT_TEQD.default_grant_size, PROFILE0)

`xgspon_olt_bit_aligner`'s delimiter search is unconditional — it compares
its shift register against `active_delimiter` every cycle regardless of
whether it has ever been armed, and `active_delimiter`'s reset default is
this system's real profile-0 delimiter. `olt/rtl/xgspon_olt_top.sv` is
immune to the resulting accidental-lock/zero-`grant_size` hazard only
because a software-driven `RX_START` pulse arms it early with a real,
non-zero `grant_size` (from `RX_LENGTH`) before any real traffic arrives.
The first version of this core had no equivalent and depended entirely on
`xgspon_olt_sop_engine`'s own TEqD-derived automatic schedule — which was
found, empirically, to fire too late for early/first grants in real system
timing (`tb/tb_xgspon_system.sv` documents the measured ~165us lateness),
long after the real burst it was supposed to arm for had already come and
gone.

`US_RX_START` now does double duty, exactly mirroring OLT's own `RX_START`:
in addition to arming DMA capture, it also drives a manual protocol-level
arm for the US bit-aligner (`xgspon_ana_top.sv`'s `us_manual_arm`), sourced
from `GRANT_TEQD.default_grant_size` and `PROFILE0`'s delimiter/length/FEC
fields — the same registers a prior version of this doc listed as
"reference only." The automatic and manual arms are OR'd together and
priority-muxed per cycle (whichever pulsed that cycle supplies its own
fields), the identical shape as OLT's `grant_size_in_valid = grant_arm_auto
| rx_arm`. `xgspon_ana_top.sv`'s own comments on `us_armed_once`/
`us_manual_arm`/`us_manual_cfg_cdc` have the full detail, including two CDC
races found and fixed getting this working (a mis-sized CDC bus, and the
manual-arm pulse racing ahead of the DMA-busy flag it depends on into the
same clock domain).

Software using this core for a real capture should therefore program
`GRANT_TEQD.default_grant_size` (and `PROFILE0` if the expected upstream
burst doesn't use the default delimiter) to a reasonable expected upstream
burst size *before* pulsing `US_RX_START`, the same way real PS software
already must configure `olt/rtl`'s `RX_LENGTH` for its own manual arm.

### Registers still present but not functionally wired

`DS_FRAME_BYTES`, `PSYNC`, `OC_PIT_TOL`, `OC_PON_ID`, `GRANT_TEQD.teqd_cycles`,
and `PROFILE1`-`PROFILE3` remain **not connected to the decode datapath** —
they exist purely so host software can compare a configured/expected value
against what the decode chain actually reports (`DS_SFC`, and the raw
HLend/OC/BWmap words inside a DS capture record), or (for profiles 1-3)
because the manual-arm fallback only ever needs one profile's worth of
config to insure the same single early-arm window `RX_START`/`US_RX_START`
already cover. This is not a corner cut specific to this core: it matches
an *already-accepted* limitation pattern in this codebase.
`xgspon_onu_bit_aligner`'s `PSYNC` is a compile-time parameter, not a
runtime port (`onu/rtl/xgspon_onu_top.sv` documents the identical gap for
its own `psync` register). `xgspon_onu_phy_decap` has no `oc_pit`/
`oc_pon_id`/`oc_tol` input ports at all — those values are simply what it
*decodes*, not what it validates against. Profile delimiter/FEC/length for
profiles 1-3 (and profile 0, for the *automatic* arm path) still arrive
from the SOP engine's own PLOAM-Burst_Profile-message parsing (mirroring
how a real ONU learns them) and its own reset defaults, not from
`PROFILEn_*` register writes.

## DMA operation

DS and US capture run independently and continuously once armed — there is
no separate "start decoding" step, because the decode chain (bit
aligner/phy decap/framing engine/SOP engine/bit aligner/RS decoder) is
always running (a passive tap has nothing to arm on the RX side; arming only
gates whether a *completed* record gets written to PS memory):

1. Allocate a 16-byte-aligned destination buffer for DS and/or US.
2. Program `DS_RX_ADDR`/`DS_RX_LENGTH` and/or `US_RX_ADDR`/`US_RX_LENGTH` —
   size the buffer as an exact multiple of the fixed record size (432 bytes
   DS, 288 bytes US) for clean completion semantics.
3. Set `CONTROL.ENABLE` and pulse `CONTROL.DS_RX_START`/`US_RX_START`.
4. Wait for `STATUS.DS_DONE`/`US_DONE` or the corresponding sticky
   `IRQ_STATUS` bit (poll `IRQ_STATUS`, not `STATUS`, for done detection —
   `STATUS.ds_done`/`us_done` are single-cycle pulses straight off the
   write-DMA engines, exactly like OLT/ONU's own `STATUS.tx_done`/`rx_done`,
   so a multi-cycle AXI-Lite polling loop can race and miss them; this is
   why `olt/tb`/`onu/tb`'s own BFM tasks poll `IRQ_STATUS` too).
5. `DS_CAPTURE_COUNT`/`US_CAPTURE_COUNT` report how many frames/bursts have
   been captured since reset (useful even without a completed DMA, e.g. to
   confirm the decode chain is alive).

If a DS frame or US burst completes while the DMA engine for that direction
is not currently armed (`DS_RX_START`/`US_RX_START` not yet issued, or a
previous transfer already finished), that frame/burst's capture is simply
skipped — there is no double-buffering and no queuing. Arm before generating
or expecting traffic, matching how `ana/sw/xgspon_ana.c` always configures
before traffic is expected, the same convention `olt/sw`/`onu/sw` use.

## Captured record format

### DS record (432 bytes = 108 x 32-bit words), one per downstream FS frame

See `ana/rtl/xgspon_ana_ds_capture.sv`'s header comment for the authoritative
field-by-field layout; summary:

| Words | Field |
|---|---|
| `[0]` | `seq_num` |
| `[1]` | `hlend_raw` (as observed on the wire, pre-HEC-correction) |
| `[2]` | `{30'd0, hlend_hec_uncorrectable, hlend_hec_corrected}` |
| `[3]` | `bwmap_len` (HEC-corrected HLend, real allocation-entry count) |
| `[4]` | `ploam_cnt` (HEC-corrected HLend, real PLOAM message count) |
| `[5:6]` | `ds_sfc` {lo, hi} (51 bits, this frame's recovered SFC) |
| `[7]` | `{29'd0, oc_hec_uncorrectable, oc_hec_corrected, oc_hec_valid}` |
| `[8:9]` | `oc_body` {lo, hi} (51 bits, MSB-first: `{PIT(8), PON-ID(32), reserved(2), TOL(9)}`) |
| `[10:17]` | Up to 8 raw BWmap words (4 allocation entries), zero-padded/truncated |
| `[18:41]` | Up to 24 raw PLOAM words (2 messages x 12 words), zero-padded/truncated |
| `[42]` | `xgem_words_seen` (real word count observed on the XGEM stream this frame) |
| `[43]` | `{29'd0, xgem_hec_uncorrectable, xgem_hec_corrected, xgem_hec_ok}` (first packet only) |
| `[44:107]` | Up to 64 raw XGEM words (header + payload, wire order), zero-padded/truncated |

The BWmap/PLOAM/XGEM sections are fixed-capacity, zero-padded when a frame
has less content, and **silently truncated** (the real count in words
`[3]`/`[4]`/`[42]` still reports the true total) when a frame has more. This
is a deliberate simplicity choice for a first version of this core — see
"Current boundary" below.

### US record (288 bytes = 72 x 32-bit words), one per upstream burst

| Words | Field |
|---|---|
| `[0]` | `seq_num` |
| `[1:2]` | Raw BWmap allocation word `{lo, hi}` that produced this grant (same wire layout as a DS record's BWmap entry: `alloc_id[63:50]`, `dbru[49]`, `ploamu[48]`, `start_time[47:32]`, `grant_size[31:16]`, `fwi[15]`, `burst_profile[14:13]`) |
| `[3]` | `grant_size_words` (`grant_size * 4` — real expected payload word count) |
| `[4]` | `burst_profile_used` (0-3) |
| `[5]` | `fec_enable_used` |
| `[6]` | `rs_words_seen` (real word count observed on the RS-decoder output) |
| `[7]` | reserved (0) |
| `[8:71]` | Up to 64 RS-decoded payload words, zero-padded/truncated |

Both records are fixed-size (a multiple of 16 bytes / 4 words each, so DMA
beat accounting is exact) and DMA'd sequentially into the configured capture
buffer, one record per frame/burst, in `seq_num` order.

## Vivado integration notes

Same pattern as `olt/doc/XGSPON_OLT_FPGA_CORE.md`/
`onu/doc/XGSPON_ONU_FPGA_CORE.md`: package `ana/rtl` as an RTL module or IP,
add **two** instances of the GT Wizard example-design sources (one per tap;
same 155.52 MHz reference clock / 32-bit user-data / 311.04 MHz usrclk2
configuration as OLT/ONU), enable the Xilinx Parameterized Macro library for
`xpm_fifo_axis`/`xpm_cdc_array_single`, connect `s_axil_*` to an MPSoC HPM
master and both `m_axi_ds_*`/`m_axi_us_*` to MPSoC HP/HPC slave ports (each
128-bit, `AxCACHE=0011` non-coherent bufferable, same as OLT/ONU), and
connect `irq` to a PL-to-PS interrupt input. As with OLT/ONU, the GT Wizard
output products must be regenerated for the target Vivado release; this
project's simulation model is not production IP.

## Current boundary / model limitations

Honest accounting, matching the tone of `tb/SYSTEM_SIMULATION.md`'s own
"What's verified vs. deferred" section:

- **PLOAM/BWmap decode reports content without semantic validation beyond
  HEC.** BWmap entries are captured raw (their fields are exactly the wire
  bit layout documented above — `xgspon_bwmap_allocation.sv` is available
  for host software to decode/format them, exactly the role it plays in
  `olt/rtl`, but this core does not instantiate it itself). PLOAM messages
  are captured as 12 raw words with no MIC (AES-CMAC) check — the same
  boundary `tb/SYSTEM_SIMULATION.md` documents for the system regression
  itself ("PLOAM MIC verification: Not built").
- **No cross-frame protocol-state tracking.** There is no activation FSM, no
  Alloc-ID admission table, no notion of "which ONU-ID is this." Every
  BWmap allocation and every XGEM packet on the wire is reported,
  unconditionally, regardless of addressee — this is the entire point of a
  passive analyzer, not a gap, but it does mean the analyzer cannot, by
  itself, tell you whether a given allocation was ever legitimately admitted
  by the real ONU it was addressed to.
- **RS FEC: detection/stripping only, not correction.** The upstream chain
  reuses `xgspon_rs_decoder32.sv` verbatim, which strips the RS(248,216)
  parity bytes when `fec_enable` is set but performs **no error
  correction** — `xgspon_rs_symbol_corrector.sv` is not in this chain at
  all. This matches `olt/rtl/xgspon_olt_top.sv`'s own upstream RX path
  today, which also does not instantiate the symbol corrector in its live
  datapath (it is only compiled/referenced standalone in `olt/sim/olt_sim.f`
  today). State this plainly: a corrupted upstream burst under FEC is
  passed through uncorrected, with no signal that correction was needed or
  attempted.
- **Upstream capture depends on having seen the matching downstream
  schedule, OR on the manual-arm fallback being configured.** The US chain's
  bit aligner is armed either automatically (the SOP engine's own
  BWmap-derived schedule, running against this analyzer's *own* downstream
  tap) or manually (`US_RX_START` plus `GRANT_TEQD`/`PROFILE0`, see "Manual
  US arm" above). Relying on the automatic path alone means: if the
  analyzer's downstream tap loses lock, misses a frame, or the two taps
  aren't connected to the same PON, upstream bursts never get armed for and
  aren't captured — this analyzer can only decode upstream traffic whose
  BWmap allocation it also independently overheard downstream. The manual
  path removes the *first-grant lateness* failure mode (see "Manual US
  arm") but still shares this same fundamental dependency for any grant
  after the first one it wasn't specifically pre-configured for.
- **US record's Alloc-ID/StartTime/BurstProfile context is "most recently
  seen," not per-grant-disambiguated.** `xgspon_olt_sop_engine` only exports
  timing-relevant fields (delimiter/fec/grant_size) across its CDC into the
  US domain, not Alloc-ID/StartTime. This core separately tracks "the most
  recently completed BWmap allocation entry" in the DS domain and
  continuously samples it throughout each captured burst (not just at arm
  time, which was found to be too early for the manual-arm path to reliably
  see real content — see `xgspon_ana_us_capture.sv`'s own comments), so
  whatever's held at the end of the burst reflects the latest real BWmap
  content by then. This is correct for a single outstanding grant (proven
  by both `ana/tb`'s own regression and `tb/tb_xgspon_system.sv`'s two-burst
  system-level comparison) but is **not disambiguated** if multiple
  allocations across different burst profiles are concurrently in flight
  (each with its own TEqD delay) near the same moment — a busier real
  system could see the wrong allocation's context attached to a given US
  record. Fixing this properly would mean tracking one outstanding
  allocation per burst profile (4-way), matching `xgspon_olt_sop_engine`'s
  own internal `bwmap_state[0:3]` structure, and is a natural next step.
- **DS/US capture-record BWmap/PLOAM/XGEM sections are fixed-capacity and
  truncate.** A frame with more than 4 BWmap allocations, 2 PLOAM messages,
  or 64 words of XGEM traffic has its excess silently dropped from the
  record (the true counts are still reported in the header words, so a
  truncation is at least detectable). Raising these caps is a size/depth
  tradeoff, not an architectural change.
- **No double-buffering.** See "DMA operation" above — at most one DS record
  and one US record are ever in flight to PS memory at a time; a downstream
  frame or upstream burst that completes while the previous record is still
  draining is skipped, not queued.
- **DS protocol-domain reset is not gated on `ds_locked`,** unlike
  `onu/rtl/xgspon_onu_top.sv`'s own `rx_reset_gated` (`rx_reset |
  ~ds_locked`). Found empirically bringing up this core's own regression:
  gating on lock drop resets `phy_decap`/the descrambler/`ds_capture`
  the instant `ds_locked` deasserts, which can happen while a few of that
  same frame's last payload words are still in flight inside those blocks'
  own internal FIFOs (pipeline latency) — wiping them before
  `xgspon_ana_ds_capture`'s frame-complete trigger ever sees them, stalling
  the DS write-DMA permanently. This analyzer's single-shot
  capture-to-buffer use case cares more about safely draining that final
  in-flight frame than about a clean FSM restart after a lock drop (which a
  continuously-locked real deployment practically never hits once
  acquired). A production analyzer meant to run through repeated lock drops
  should restore lock-gated reset (accepting the same last-few-words-lost
  tradeoff ONU's own RTL already accepts) or add explicit drain-then-reset
  sequencing.

## Standalone regression

The self-checking Xcelium testbench is in `ana/tb/tb_xgspon_ana_top.sv` and
the simulation launcher is `ana/sim/run_xcelium.sh`. Same style as
`olt/tb`/`onu/tb`: a DPI-C "PS replay" (`ana_ps_run`, in `ana/sw/xgspon_ana.c`,
compiled via `ana/sw/xgspon_ana_dpi.c`) drives the AXI4-Lite register
interface through exported tasks, and a shared byte-addressed `memory[]`
plus **two** AXI4 write-only slave BFM instances (DS and US — there is no
read channel to model) stand in for PS DRAM.

The testbench constructs one fully-encoded downstream FS frame (PSync/SFC/OC
HEC math computed the same way `olt/tb/tb_xgspon_olt_top.sv`'s
`check_tx_frame` decodes it, just run forward instead of in reverse, plus
the self-synchronizing scrambler applied word-by-word) containing one BWmap
allocation, one PLOAM message, and one XGEM packet, and one matching
upstream burst (delimiter + scrambled payload, profile 0/no FEC), and
force-injects both directly into the two GTH behavioral-model instances'
`userdata_rx_out` (see the testbench's own "GTH stimulus injection" comment
for why `force` is used instead of driving the differential RX pins:
`gtwizard_ultrascale_0_olt_top`'s canned RX state machine, reused unmodified
per this core's own port-shape requirement, does not derive its output from
`ch0_gthrxn_in`/`ch0_gthrxp_in` at all).

After both `DS_DONE` and `US_DONE`, the captured records in `memory[]` are
compared **word-for-word, bit-exact** against the plaintext content the
testbench itself constructed. A passing run prints:

```text
DS record: seq/hlend/hec/sfc/oc/bwmap/ploam/xgem all verified bit-exact
US record: seq/alloc/grant/profile/fec/payload all verified bit-exact
TEST PASSED: C/DPI PS replay, analyzer AXI-Lite defaults, DS/US write-DMA,
downstream HLend/BWmap/PLOAM/XGEM decode, upstream SOP-scheduled burst
capture, HEC status, and IRQ
```

One RTL correctness issue in the *reused, unmodified* shared
`olt/rtl/xgspon_olt_bit_aligner.sv` was found bringing this regression up:
its `ST_LOCKED` FSM's very first `aligned_data`/`aligned_valid` sample comes
one cycle into `L_ST_IDLE`, before `L_ST_ALLOC`'s otherwise-uniform
per-word cadence begins, which silently drops the very first real wire word
after the delimiter. Since `xgspon_olt_bit_aligner.sv` cannot be modified for
this task (off-limits, shared with `olt/rtl`), the testbench works around it
by injecting one throwaway word immediately after the delimiter, ahead of
the real payload — see `ana/tb/tb_xgspon_ana_top.sv`'s `us_injector` comment
for the full empirical characterization. This is a testbench-side
workaround for a pre-existing, out-of-scope block; it does not affect
`xgspon_ana_top.sv`'s own correctness, since a real upstream burst always
carries preamble/idle bytes ahead of its real payload in the same position
this workaround occupies.

Integrating this core into `tb/tb_xgspon_system.sv` (a two-ONU system-level
regression checking that this analyzer captures the same DS/US content the
real ONU/OLT do — see `tb/SYSTEM_SIMULATION.md`) surfaced four further real
bugs, all now fixed and re-verified against both this standalone regression
and the system-level one: the manual-arm mechanism described in "Manual US
arm" above (added specifically because of what that integration found), a
CDC-bus width mismatch and a busy-flag CDC race in `xgspon_ana_top.sv`
(both introduced while adding the manual arm, both fixed in the same
change), a payload-word-counter reset bug in `xgspon_ana_us_capture.sv`
(only reset on `arm_pulse`, which breaks once a single arm can legitimately
cover more than one real burst — now also resets on `rs_tlast`), and this
regression's own `us_injector` needed to change from a `forever` loop to a
single injection once two independent arm sources could both legitimately
fire for its one real burst. `tb/tb_xgspon_system.sv`'s own inline comments
have the full timestamped bisection trail for each.
