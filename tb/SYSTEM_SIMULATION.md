# Two-ONU XGS-PON System Regression — Synthesizable Cores

## Purpose

`./sim` is a behavioral golden-reference model of a complete two-ONU XGS-PON
link (`OLT_PL_top`/`ONU_PL_top`, driven by `tb_xgspon_analyzer.sv`). `./olt`
and `./onu` are separately-built **synthesizable** MPSoC cores
(`xgspon_olt_top`/`xgspon_onu_top`: AXI4-Lite config, AXI4 DMA, real GTH
shell) that originally implemented only the transport/framing boundary —
their own docs listed PLOAM, activation, BWmap/Alloc-ID admission, XGEM
filtering, downstream HEC correction, and RS FEC as features not yet
duplicated from `./sim`.

This directory closes that gap in two parts:

1. **`olt/rtl` and `onu/rtl` were extended** with the missing protocol
   blocks, ported from `./sim`'s golden reference, so the synthesizable
   cores now implement BWmap-driven upstream scheduling, the ONU activation
   FSM (O1–O7), PLOAM decode, Alloc-ID admission, downstream HEC correction,
   XGEM Port-ID filtering, and RS(248,216) FEC — matching what `sim`'s own
   `OLT_PL_top`/`ONU_PL_top` actually integrate (not more; see
   [Scope decisions](#scope-decisions) below).
2. **This directory (`./tb`) is a new system-level regression** that
   instantiates one `xgspon_olt_top` and two `xgspon_onu_top` cores over a
   new functional medium model and drives them exactly the way real PS
   software would — AXI4-Lite register programming plus AXI4 DMA — to prove
   the ported RTL actually works end to end, not just in isolation.

## Running the regression

```bash
cd /data/analyzer/tb
source /home/harry/xc2307.env
./run_xcelium.sh
```

A passing run ends with:

```text
STAGE A TEST PASSED: ONU1 DS=2/2, ONU2 DS=1/1, US bursts=2/2, collisions=0, errors=0, analyzer DS match=yes, analyzer US match=yes
```

The standalone regressions this work is built on top of must also still
pass unmodified:

```bash
cd /data/analyzer/olt/sim && ./run_xcelium.sh   # TEST PASSED: ... PSBd, scrambling, delimiter alignment, and IRQ
cd /data/analyzer/onu/sim && ./run_xcelium.sh   # TEST PASSED: ... downstream DMA/deframing, upstream DMA/burst overhead, ...
cd /data/analyzer/ana/sim && ./run_xcelium.sh   # TEST PASSED: ... DS/US write-DMA, downstream ... decode, upstream ... capture, ...
```

All four complete in a few seconds of wall time.

## The protocol analyzer (`dut_ana`)

`./ana` is a separate, passive, RX-only protocol analyzer core (see
`ana/doc/XGSPON_ANALYZER_FPGA_CORE.md`) — it taps both the downstream and
upstream signals with two independent GTH channels, decodes the real
protocol on both using blocks reused unmodified from `olt/rtl`/`onu/rtl`,
and DMAs fixed-size capture records out to PS memory. It never transmits
and never participates in admission — it reports everything it sees.

This regression adds a fourth DUT, `dut_ana`, tapped into the same medium
as the other three: its downstream GTH input gets the identical broadcast
source ONU1/ONU2 already receive from `dut_olt`, and its upstream GTH input
gets the literal same `onu2_mux_select`-arbitrated signal `dut_olt`'s own
receiver sees — it is not an independently-arbitrated copy, it watches the
same medium. Both taps use the same hierarchical-force idiom described
above. The analyzer's AXI4-Lite config and its two write-only AXI4 DMA
masters (`m_axi_ds_*`/`m_axi_us_*`) are driven and backed by BFMs the same
way the other three DUTs are.

**The actual check**: after the round trip, the analyzer's DMA'd-out DS
capture record is compared word-for-word against ONU1's own already-verified
downstream header capture, and its US capture record is compared
word-for-word against the OLT's own already-verified upstream burst
capture — not against a separately-computed golden reference, but directly
against what the real DUTs already proved they received correctly. Both
comparisons are bit-exact:

```text
ANALYZER DS MATCH: frames=2 hlend_mismatches=0 bwmap_words=16(mismatches=0) ploam_words=24(mismatches=0), all bit-exact
ANALYZER US MATCH: payload_words=32 (burst0 mismatches=0, burst1 mismatches=0), all bit-exact
```

### Bugs found integrating the analyzer into a real system

The analyzer's own standalone regression (`ana/sim`) already passed before
this integration, but exercising it against *real*, DMA-scheduled,
multi-burst system traffic (rather than a single hand-injected burst
timed to arrive exactly when expected) surfaced four further real bugs —
none of them testbench issues, all now fixed in `ana/rtl` and re-verified
against both regressions:

1. **No manual arm for the US bit-aligner.** `olt/rtl/xgspon_olt_top.sv`
   arms its reused `xgspon_olt_bit_aligner` two ways — an automatic,
   SOP-engine-derived schedule, and a software-driven manual fallback that
   fires early with a real, register-configured `grant_size`. The analyzer
   only had the automatic path, which was found to fire ~165us late for
   early/first grants in this system's real timing (confirmed: `dut_olt`'s
   own internal automatic arm has the identical lateness — OLT is just
   insured against it ever mattering). Without a fallback, the shared bit
   aligner's unconditional delimiter search would lock onto a real burst
   before ever being meaningfully armed, with `grant_size` still at its
   reset value of 0 — an unsigned underflow that tries to capture 262,144
   words instead of the real burst's few dozen. Fixed by adding the same
   manual-arm mechanism to `ana/rtl/xgspon_ana_top.sv` (see
   `ana/doc/XGSPON_ANALYZER_FPGA_CORE.md`'s "Manual US arm"), driven by the
   existing `US_RX_START` register pulse.
2. Two CDC bugs surfaced building that mechanism: a manual-arm config CDC
   bus declared 100 bits wide for an 85-bit packed value (shifting every
   field above `grant_size` by 15 bits), and the arm-pulse CDC racing ahead
   of the DMA-busy-flag CDC it depends on into the same clock domain
   (fixed with the same 2-cycle head-start delay idiom already used
   elsewhere in this file for `ds_grant_send_toggle`).
3. **`xgspon_ana_us_capture.sv`'s payload-word counter only reset on
   `arm_pulse`.** Correct when one arm covers exactly one burst, but not
   once a single early manual arm can legitimately cover multiple real
   bursts — the second burst's words appended past where the first burst's
   ended instead of starting over, while the drain path always read from a
   fixed base, silently re-emitting the first burst's payload for every
   capture after it. Fixed by also resetting on `rs_tlast`.
4. Relatedly, the record's Alloc-ID/StartTime/BurstProfile context was
   latched at arm time — correct for the automatic path (arm and real
   content are synchronized) but not the manual path (arm fires before any
   real content has necessarily been decoded yet). Fixed by continuously
   tracking that context through each burst's full duration instead of
   snapshotting once.

See `tb_xgspon_system.sv`'s own inline comments (search `ANALYZER US
MATCH`) for the full timestamped bisection trail behind each of these.

## Topology

```text
                         downstream broadcast (medium model)
        +----------------------------+----------------------------+
        |                            |                            |
   xgspon_olt_top              xgspon_onu_top               xgspon_onu_top
   (dut_olt)                   ONU1 (dut_onu1)               ONU2 (dut_onu2)
        |                            |                            |
        +------- upstream combiner --+----------------------------+
                  (active-select mux, 16-cycle ONU2 drain hold,
                   collision detection)
```

Both ONU cores are the **same compiled RTL image**; they're told apart at
runtime, not at compile time (unlike `sim`, which instantiated one
parameterized `ONU_PL_top` per simulated ONU). ONU1 keeps every register
reset default; ONU2 is provisioned at runtime with a distinct VSSN
(`0x87654321` vs. ONU1's `0x12345678`) and XGEM Port-ID (`0x1002` vs.
`0x1001`), matching `sim/srcs/rtl/xil_defaultlib/tb_xgspon_analyzer.sv`'s
`u_ONU2` instantiation. Both instances set the new `LEGACY_TX_FALLBACK(0)`
parameter (see below).

### The medium model (`xgspon_medium_model.sv`)

Per the approved design decision, this is a **word-level functional
pass-through**, not a real bit-serial SERDES model:

- New `gtwizard_ultrascale_0_olt_top`/`gtwizard_ultrascale_0_onu_top`
  modules keep the exact port signatures the existing (already-verified)
  `xgspon_olt_top.sv`/`xgspon_onu_top.sv` instantiate — clock generation and
  reset sequencing are reused verbatim from the standalone regressions'
  behavioral stand-ins (`olt/sim/xilinx_behavioral_models.sv`,
  `onu/sim/onu_gth_behavioral_model.sv`), which are proven correct.
- Unlike those standalone stand-ins (which fabricate a **canned** RX
  response, ignoring what was actually transmitted — fine for one isolated
  DUT, useless for three that must really talk to each other), this
  model's `userdata_rx_out` is a plain externally-driven register with no
  internal state machine.
- The actual cross-DUT transport happens in `tb_xgspon_system.sv` via
  hierarchical procedural assignment — the same idiom the standalone
  regressions already use for testbench-to-DUT-internal injection (e.g.
  `dut.gth_i.inject_ds`), just running continuously:
  `dut_onu1.gth_i.userdata_rx_out <= dut_olt.gth_i.userdata_tx_in;` each
  `rx_usrclk` edge, broadcast to both ONUs downstream, and an
  active-select mux upstream (ported from `tb_xgspon_analyzer.sv`'s
  `onu2_mux_select`/`onu2_mux_hold`/`onu2_mux_release_count` arbitration,
  tapping each ONU's `phy_encap_tvalid` the same way `sim`'s testbench
  taps `u_ONU.phy_encap_tvalid`).
- **Model limitation**: this assumes the OLT's `tx_usrclk` and each ONU's
  `rx_usrclk` domains are effectively aligned (all generated with the same
  nominal period from independent but structurally-symmetric free-running
  counters). There is no elastic-buffer CDC in the medium itself, unlike a
  real GTH. This is an intentional simplification, not an oversight —
  see the plan this work was built from for the alternative considered
  (reusing the real Xilinx GT Wizard IP) and why it was rejected (heavy,
  tool/license-dependent, and explicitly what `olt/doc`/`onu/doc` say not
  to package).

## What changed in `olt/rtl` and `onu/rtl`

### Ported protocol blocks (new files)

| Feature | New file(s) | Ported from (`sim/srcs/rtl/xil_defaultlib/`) |
|---|---|---|
| BWmap-driven SOP scheduling, grant metadata capture | `olt/rtl/xgspon_olt_sop_engine.sv` | `SOP_engine.sv` |
| PSBd (PSync+SFC+OC) construction | `olt/rtl/xgspon_olt_sfc.sv`, `xgspon_olt_phy_encap.sv` | `olt_SFC.sv`, `olt_PHY_encap.sv` |
| Upstream delimiter lock keyed off scheduled grant | `olt/rtl/xgspon_olt_bit_aligner.sv` | `olt_bit_aligner.sv` |
| Upstream RS(248,216) decode | `olt/rtl/xgspon_rs_decoder32.sv`, `xgspon_rs_symbol_corrector.sv` | same names |
| BWmap allocation decode / HEC validate-correct (shared) | `olt/rtl/xgspon_bwmap_allocation.sv`, `xgspon_hec_corrector.sv` | same names |
| Self-sync scrambler/descrambler, XGEM buffering (shared) | `olt/rtl/xgspon_ds_scrambler32.sv`, `xgspon_ds_descrambler32.sv`, `simple_fifo.sv` | `ds_scrambler32.sv`, `ds_descrambler32.sv`, `simple_fifo.sv` |
| Alloc-ID admission / activation gating | `onu/rtl/xgspon_onu_alloc_id_manager.sv` | `onu_alloc_id_manager.sv` |
| Activation FSM (O1–O7) | `onu/rtl/xgspon_onu_activation_fsm.sv` | `onu_activation_fsm.sv` |
| Downstream HLend/BWmap/PLOAM/XGEM split + HEC correction | `onu/rtl/xgspon_onu_ds_framing_engine.sv` | `onu_ds_framing_engine.sv` |
| PLOAM decode, EqD/burst-profile extraction | `onu/rtl/xgspon_onu_ploam_engine.sv` | `onu_ploam_engine.sv` |
| BWmap CDC into TX clock domain | `onu/rtl/xgspon_onu_bwmap_engine.sv` | `onu_bwmap_engine.sv` |
| XGEM Port-ID filter | `onu/rtl/xgspon_onu_xgem_filter.sv`, `xgspon_onu_xgem_port_filter.sv` | same names |
| Downstream bit alignment / PSBd search | `onu/rtl/xgspon_onu_bit_aligner.sv` | `onu_bit_aligner.sv` |
| Burst-profile-aware upstream TX (preamble/delimiter/RS-encode) | `onu/rtl/xgspon_onu_phy_encap.sv`, `xgspon_rs_encoder32.sv` | `onu_PHY_encap.sv`, `xgspon_rs_encoder32.sv` |
| PSBd/SFC/OC recovery + OC HEC | `onu/rtl/xgspon_onu_phy_decap.sv` | `onu_PHY_decap.sv` |

`xgspon_olt_top.sv`/`xgspon_onu_top.sv` were rewired to use these blocks in
place of the old simplified `xgspon_olt_tx_framer32`/`xgspon_olt_rx_aligner32`/
`xgspon_scrambler32` (OLT) and `xgspon_onu_tx_burst32`/`xgspon_onu_rx_deframer32`
(ONU) chains — those old files are left on disk, unused, in case anything
else references them. The outer AXI4-Lite/AXI4/GTH interface and register
maps are **unchanged** — every existing register keeps its address, reset
value, and bit layout; `olt/tb`, `onu/tb`, `olt/sw`, `onu/sw` all keep
working against them unmodified.

### The `LEGACY_TX_FALLBACK` parameter

`onu/rtl/xgspon_onu_top.sv` gained one new module parameter,
`LEGACY_TX_FALLBACK` (default `1`). The old `xgspon_onu_tx_burst32` fired an
upstream burst immediately once TX DMA data was available; the ported
`xgspon_onu_phy_encap` correctly waits for a real admitted BWmap grant
instead. `onu/tb`'s fixed standalone regression drives synthetic stimulus
with no real BWmap content and checks for a burst within a few dozen
cycles — structurally incompatible with real grant-gated admission — so a
small inline fallback reproducing the old immediate-burst behavior was
added, gated by parameter (not a register, so the AXI-Lite map stays
unchanged) rather than always-on: any instance participating in real
BWmap scheduling — both ONUs in this directory — sets
`.LEGACY_TX_FALLBACK(0)` to disable it. Leaving it enabled in a real system
would let a pre-activation TX DMA transfer hijack and immediately burst out
data that should have waited for its real scheduled grant.

### Real bugs found and fixed along the way

None of these were testbench workarounds — they're genuine RTL fixes,
each individually verified to keep both standalone regressions
(`olt/sim/run_xcelium.sh`, `onu/sim/run_xcelium.sh`) passing:

1. **`xpm_fifo_axis` combinational loop** (behavioral primitive stub, not
   real Xilinx IP) — `full` was computed from the *next* write-pointer
   value, which itself depended on `tready = !full`, a genuine zero-time
   cycle. Never triggered before because nothing in the OLT sim previously
   instantiated `xpm_fifo_axis`; the ported SOP engine's internal BWmap
   FIFO was the first real user. Fixed by comparing the *registered*
   write-pointer instead, matching the already-correct `empty` pattern.
2. **`xgspon_olt_phy_encap.sv` — PSBd re-insertion only on real `tlast`.**
   A real `tlast` fires once per DMA transfer, not once per FS frame,
   so a continuous multi-frame DMA never re-inserted PSBd at all. Fixed
   with an internal periodic word counter (`FS_FRAME_WORDS`) as an
   additional trigger alongside real `tlast`.
3. **`xgspon_olt_sfc.sv` — same bug, one layer over.** `phy_encap`'s fix
   (above) re-inserted a correctly-incremented SFC into every frame's PSBd,
   but the separate SFC-counter module that seeds the *scrambler* was never
   given the same periodic trigger, so frame 2 onward was scrambled with a
   stale seed while advertising a fresh one in its own PSBd — every ONU's
   descrambler re-seeded correctly and then decoded garbage. Fixed by
   giving `xgspon_olt_sfc.sv` the identical periodic re-seed trigger.
4. **`xgspon_onu_xgem_port_filter.sv` — `DROP` state deadlock.** The state
   never asserted `s_axis_tready`, so a malformed/oversized mid-packet word
   could permanently stall the filter (it needs to see `tlast` to exit
   `DROP`, but wouldn't accept further words to reach one). This silently
   stalled the ONU's entire downstream receive path via the shared
   descrambler-ready fan-out. Fixed by asserting `s_axis_tready` in `DROP`
   too.
5. **`xgspon_olt_bit_aligner.sv` — two extra words per captured burst.**
   The locked-state FSM drove `aligned_valid` high across an entire
   `L_ST_HEADER`→`L_ST_ALLOC`→`L_ST_TAILER` sequence while only budgeting
   `grant_size*4` words in `L_ST_ALLOC`'s own counter, and `aligned_last`
   was a registered flag misaligned by one cycle. Harmless for a single
   isolated capture (the RX FIFO chain starts empty), but the 2 leftover
   words from one ONU's burst corrupted the *next* ONU's capture in a real
   multi-burst system. Fixed by removing the redundant header state,
   gating `aligned_valid` to the real allocation words only, and making
   `aligned_last` combinational so it lands on the true final word.

## What's verified vs. deferred

This regression proves a **real, DMA-driven, two-ONU discovery-grant round
trip**: both ONUs independently reach activation state O2 (Serial Number),
each admits a genuine BWmap discovery allocation (Alloc-ID `0x3fff`,
`PLOAMu` set, `DBRu` clear, correct BCH HEC) broadcast to both over the
medium model, and each transmits a real upstream burst through the actual
`xgspon_onu_phy_encap` TEqD/BWmap-FIFO admission path, captured bit-exact by
the OLT through the real SOP-engine-scheduled `xgspon_olt_bit_aligner`, with
zero medium collisions — all checked via real AXI4 DMA'd PS memory content,
not hierarchical shortcuts.

It does **not** yet cover the full pass-criteria list in
`doc/XCELIUM_SELF_CHECKING_SIMULATION.md`. This was a deliberate scope
decision (further stages would be a comparable amount of additional work to
everything above) rather than an oversight:

| Category | Status |
|---|---|
| Real DMA-driven DS frame delivery, both ONUs | **Covered** |
| Real BWmap discovery-grant admission (O2-3), both ONUs | **Covered** |
| Real upstream burst TX/RX round trip, both ONUs, bit-exact | **Covered** |
| Upstream medium collision detection | **Covered** (0 collisions observed) |
| Activation through O4/O5, Assign-ONU-ID, Ranging | Not built |
| Dual-grant BWmap (BurstProfile 1/2), non-overlapping StartTimes | Not built |
| Downstream/BWmap/PSBd/XGEM HEC correction *counts* | Blocks are integrated and exercised (frame delivery depends on HLend HEC passing), but no scoreboard counts corrections the way `sim`'s testbench does |
| PLOAM MIC (AES-CMAC) verification | Not built |
| Upstream RS(248,216) FEC encode/decode/correct counts | Blocks are integrated (`xgspon_rs_encoder32`/`decoder32`/`symbol_corrector` are in the datapath) but not exercised with FEC-enabled profiles or scored |
| T-CONT queues / DBA closed loop | Reference-model source files are staged in `tb/` (`onu_tcont_queues.sv`, `olt_dba_allocator.sv`, copied unmodified from `sim`) but not wired into the filelist or instantiated |
| Security key lifecycle (`xgspon_security_context`) | Reference-model source staged (`tb/xgspon_security_context.sv`) but not instantiated |
| Upstream PLOAM construction (`xgspon_ploamu_builder`) | Reference-model source staged (`tb/xgspon_ploamu_builder.sv`) but not instantiated |
| XGEM Port-ID filter end-to-end (20/20 accept/reject) | Block is integrated (`xgspon_onu_xgem_port_filter`) but its output isn't wired to a DMA-visible path in `onu/rtl/xgspon_onu_top.sv` yet — real downstream FS *payload* (as opposed to the 116-byte HLend+BWmap+PLOAM header) has no DMA-visible path out of the ONU at all currently |
| Exact upstream timing (`TEqD + StartTime*4 - 1`), MAC-generated SOP counts | Not built |

Per `sim/VERIFICATION.md`'s own "Model limitations" section, `sim` itself
doesn't fully integrate T-CONT/DBA or PLOAM-builder-to-payload selection
into its RTL either — those stay testbench/software-side reference loops
there too. This work matches that same boundary for the features it
*does* implement; the remaining checklist items above are genuinely new
scoreboard/stimulus infrastructure, not integration gaps in the ported RTL.

## Stage R: randomized additional rounds

A second phase, "Stage R", runs after Stage A to exercise an additional
round of real traffic with **randomized payload content**, checked with the
same bit-exact rigor as Stage A. **Stage R passes** (`STAGE_R_ROUNDS = 1`),
verified bit-exact across the default seed and 5 additional
`+ntb_random_seed=<N>` values, with no regression to Stage A or to any of
the three standalone regressions (`olt/sim`, `onu/sim`, `ana/sim`). Getting
here required fixing two genuine, independently-confirmed RTL/testbench bugs
on top of the three found during initial bring-up — see "The two bugs that
were blocking a third capture" below. `STAGE_R_ROUNDS > 1` was tried and
currently hangs (see "Known limitation" below) — the passing configuration
covers exactly one additional round. This section records what was built,
what was found, and how it was fixed.

### Architecture as built

- **Reproducibility**: seed printed before anything else happens
  (`TB: random seed = <N>`), `$srandom`/`$urandom` (not `$random`),
  overridable with `+ntb_random_seed=<N>` (confirmed working:
  `xrun ... +ntb_random_seed=12345` reproducibly prints
  `TB: random seed = 12345`). Default seed is a fixed constant
  (`32'hDEC0DE01`) when no plusarg is given.
- **What's randomized**: only upstream payload *content* — fresh
  `$urandom()` words DMA'd into ONU2's TX buffer each round, replacing the
  fixed `upstream_pattern2`/BEEF pattern Stage A uses. Grant shape
  (Alloc-ID/DBRu/PLOAMu/GrantSize/Profile), which ONU is granted, and the
  round count are all fixed — see below for why.
- **Frame construction**: additional frames are built into the *same*
  combined TX buffer immediately following Stage A's own `NUM_FRAMES`
  frames, and sent in Stage A's own single continuous OLT TX transfer (its
  `TX_LENGTH` write now covers `NUM_FRAMES + STAGE_R_ROUNDS` frames). A
  design that instead issued a *second*, separate `TX_START` for Stage R's
  frames was tried first and rejected — see "Bug 2" below.
- **Every Stage R round targets ONU2, not "alternating"** between ONU1 and
  ONU2. This is a deliberate, verified-necessary scope decision, not an
  oversight: direct inspection of `ds_frame.hex` (the real, unmodified
  activation-script content this project's `sim` reference produced) shows
  frame 2's own real PLOAM content is a genuine Ranging_Time message that
  advances ONU1 all the way to `O5_OPERATION` — after which further
  admission requires a *different* "normal"-type grant keyed to ONU1's own
  assigned Alloc-ID (`0x333`, learned from frame 1's real Assign_ONU-ID),
  not the shared discovery Alloc-ID `0x3fff` Stage A's grants use. ONU2, by
  contrast, never receives an Assign_ONU-ID anywhere in this file (no
  line's PLOAM content matches its VSSN `0x87654321`), so it never leaves
  `O2_SERIAL_NUMBER` and keeps admitting the exact same discovery-grant
  shape indefinitely. Using ONU1 for further rounds would require
  constructing and admitting the different "normal" grant type — not
  attempted here.

### Bugs found and fixed along the way (all real, all still in the tree)

Three genuine, reproducible bugs were found and fixed while bringing this
up — none of them testbench workarounds for the fourth, still-open issue
below:

1. **Testbench frame construction — ds_frame.hex's other allocation slots
   are real content, not filler.** `apply_frame_overlay` only ever
   overlays allocation slot 0; for Stage A's frames 1-2 the other 7 slots'
   real content is harmless by construction (either `DBRu=1`, which the
   O2-3/discovery admission path requires clear, or an Alloc-ID nothing yet
   admits). But frame 3's real, unmodified slot 4 (`alloc_id=0x333,
   dbru=0, start_time=0x0800`) is genuine real operational traffic the
   file's original activation script scheduled for ONU1 — and once ONU1
   reaches `O5_OPERATION` (see above), `xgspon_onu_alloc_id_manager` admits
   *any* BWmap entry whose raw Alloc-ID matches its table, in *any* slot,
   regardless of DBRu/PLOAMu/StartTime. ONU1 admitted it and fired an
   unplanned burst using stale TX buffer content, corrupting the OLT's
   upstream capture sequence. Fixed testbench-side (not an RTL bug — ONU1
   admitting a real, correctly-HEC'd grant matching its own table is
   correct protocol behavior): every Stage R frame's non-grant slots are
   now overwritten with frame 1's own real, already-proven-inadmissible
   content (`copy_safe_other_slots`), rather than left as whatever that
   frame's own line of the file happens to contain.
2. **`tb/xgspon_medium_model.sv`'s `xpm_fifo_axis` behavioral stub silently
   dropped the AXI-Stream `tuser` field** — `assign m_axis_tuser=0;`
   unconditionally, never storing `s_axis_tuser` at all. Harmless to every
   consumer before Stage R (nothing before this needed more than one grant
   in flight per ONU), but `xgspon_onu_phy_encap.sv`'s BWmap admission
   scheduler uses 4 parallel TEqD pipeline slots, round-robined one per
   real downstream frame and distinguished *only* by
   `s_axis_fifo_bwmap_tuser` — with tuser pinned to 0, a second grant's own
   slot could never match `m_axis_fifo_bwmap_tuser==<its own slot>`,
   permanently stalling behind an earlier, already-drained entry that never
   becomes ready again. Confirmed empirically: `m_axis_fifo_bwmap_tuser`
   read back as 0 for a real, still-queued tuser=1 entry, tens of
   microseconds after it was pushed, with the FIFO's own `tready` stuck low
   the entire time. Fixed by actually storing/returning tuser through the
   stub's memory, matching real `xpm_fifo_axis` behavior.
3. **A single combined OLT TX transfer is required, not a second/per-round
   `TX_START`.** A design that sent Stage R's frames as a separate transfer
   (matching the intuition "Stage A completes, then Stage R starts") was
   built and tested first. It introduces a real gap in downstream
   transmission between the two transfers, during which **ONU1/ONU2
   genuinely lose bit-aligner lock** — confirmed empirically:
   `dut_onu1.bit_aligner_locked` observed dropping to 0 during the gap and
   back to 1 only once real data resumes. This is the same "fresh cold
   search at a TX_START boundary" hazard already documented above (the
   `MAX_FRAMES` comment), not just the narrower "duplicated PSync symbol"
   case that reasoning originally assumed was the only risk from
   `xgspon_olt_top.sv`'s `phy_encap_ready_gate`. Fixed by keeping Stage A
   and Stage R in one continuous transfer (see "Frame construction" above)
   — Stage A's own `TX_LENGTH` write now covers both stages' frames, which
   does not change Stage A's own examined behavior (its scoring only ever
   reads capture indices `0..NUM_FRAMES-1`, and each background monitor
   task only re-arms its DMA once its own previous capture is actually in
   hand, so nothing races ahead of Stage A's own scoring/banner).
4. Also found and fixed, but only a partial mitigation on its own (see bug 5
   below for the real fix): the
   OLT's SOP-engine-derived automatic bit-aligner arm can be clobbered by
   an unrelated, structurally-valid-but-inadmissible allocation entry
   elsewhere in an *earlier* frame (specifically frame 2's own real slot 4,
   which every frame in `ds_frame.hex` also carries) — confirmed via a
   `grant_size` mismatch (armed with the correct `4`, later read back as
   the wrong `1`) that depends on exactly when the testbench's own manual
   re-arm is issued relative to that unrelated automatic-arm event. Timing
   the manual re-arm to land after that event (rather than trying to race
   ahead of it) reliably keeps `grant_size`/`active_delimiter` correct
   through the real burst window — but doing so does not, by itself, fix
   issue below.

### The two bugs that were blocking a third capture

With bugs 1-4 above fixed, ONU2's real third upstream burst (Stage R's round
0) still failed to capture — the *first* time in this project's history a
THIRD real upstream capture had ever been exercised (Stage A only ever
proves two). Direct hierarchical probing (temporary,
`` `ifdef DEBUG_STAGE_R``-gated instrumentation, still left in
`tb_xgspon_system.sv`, harmless with the define undefined as in a normal
run) found two independent, both-real root causes:

5. **`olt/rtl/xgspon_olt_top.sv` — a manual arm could be silently clobbered
   by a later, unrelated automatic arm.** The SOP-engine-derived automatic
   bit-aligner arm (`grant_arm_auto`) fires on *any* structurally-valid
   BWmap allocation regardless of ONU admission state, including content in
   Stage A's own real frames. A manual arm (from the testbench's `RX_START`
   register write) had no protection against being overwritten by a later
   automatic-arm pulse for an unrelated, smaller allocation — confirmed via
   `dut_olt.bit_aligner_i.grant_size` reading `1` instead of the correct
   `4` during the real burst window. Fixed with a `manual_dominant`
   sticky-arm latch: once a manual `rx_arm` fires, further
   `grant_arm_auto` pulses are gated off until the armed-for capture
   actually completes (`rx_locked` falling edge), mirroring the priority-mux
   fix already applied once for `ana/rtl` (see
   `ana/doc/XGSPON_ANALYZER_FPGA_CORE.md`'s "Manual US arm"). Verified this
   introduces no regression to the standalone `olt/sim` regression or to
   Stage A.
6. **`tb_xgspon_system.sv` — `olt_us_monitor`'s own internal re-arm only
   covers captures made *within the same call*.** Its
   `while (us_capture_count < expected_count)` loop re-arms the OLT's next
   capture slot right after a capture, but only if a next one is still
   expected *by that call's own `expected_count`*. Stage A's initial fork
   launched it with `expected_count=EXPECTED_US_BURSTS` (2); once burst #2
   landed, the loop exited without arming a slot for a possible burst #3 —
   it had no way to know Stage R would need one. The later, separate
   `olt_us_monitor(TOTAL_US_BURSTS)` call then started a *fresh* task
   instance already past that slot, so it simply waited — forever — for a
   burst nothing had manually armed. Confirmed via arm-event tracing:
   exactly two `rx_arm=1` pulses in the whole run, both from Stage A, none
   for Stage R's round. With no manual arm, bug 5's automatic-arm clobber
   was free to reach the bit aligner unopposed. Fixed with an explicit
   re-arm write, mirroring the task's own internal one, immediately before
   the Stage R fork.

A third, separately-confirmed real issue surfaced along the way but turned
out **not** to be a blocker for this specific scenario, and was fixed
independently:

7. **`onu/rtl/xgspon_onu_phy_encap.sv`'s output reading zero, traced to
   frame 3's real, unneutralized PLOAM content.** `dut_onu2.gth_i.userdata_tx_in`
   read `32'h0` for the entire sampled burst window even with
   `phy_encap_tvalid=1` and the medium/combiner confirmed correctly routing
   ONU2. Root cause: `ds_frame.hex`'s real, unmodified frame 3 — reused
   verbatim for Stage R's round — carries a genuine `Burst_Profile` PLOAM
   message (msg type `8'h01`, broadcast `onu_id=0x3FE`) that both ONUs
   correctly apply per `xgspon_onu_ploam_engine.sv`, replacing profile 0's
   preamble/delimiter/repeat-count with different real values than the
   reset defaults. Confirmed via a direct probe on
   `dut_onu2.u_onu_phy_encap.active_preamble`/`active_delimiter` changing
   at the exact moment frame 3's PLOAM section decodes (from
   `bb521e2600000000`/`a37670c900000000`, preamble count 64, to
   `00000000bb521e26`/`000000004bde1b90`, preamble count 40) — with
   `active_preamble_length<=4`, the output mux then selects
   `active_preamble[63:32]`, which is now `0`. Fixed the same way as
   `other_slots_template` (bug 1): `copy_safe_ploam_section()` overwrites
   the reused frame's 48-byte PLOAM section (offsets 68-115) with frame 1's
   own real, already-proven-safe PLOAM bytes, verbatim — no length/count
   field needs recomputing, since HLend's PLOAM message count is unchanged
   either way.

### Known limitation

`STAGE_R_ROUNDS > 1` currently hangs. Frames beyond index 3
(`NUM_FRAMES + 1 + STAGE_R_ROUNDS - 1`, i.e. frames 4, 5, ... of
`ds_frame.hex`) each carry their own distinct real PLOAM/BWmap content that
has not been vetted the way frame 3's was (bugs 1 and 7 above) — the same
per-frame investigation would need repeating for each additional frame
`copy_safe_other_slots()`/`copy_safe_ploam_section()` don't already cover
by construction. Not attempted further; `STAGE_R_ROUNDS=1` is the verified,
passing configuration.

## Extending this regression

The staged-but-unwired files in `tb/` (`onu_tcont_queues.sv`,
`olt_dba_allocator.sv`, `xgspon_ploamu_builder.sv`,
`xgspon_security_context.sv`) are unmodified copies of `sim`'s own
reference blocks — the natural next step is instantiating them in
`tb_xgspon_system.sv` exactly as `tb_xgspon_analyzer.sv` does (see its
`u_onu1_e2e_tcont`/`u_onu2_e2e_tcont`/`u_e2e_dba`/`build_e2e_dba_bwmap` for
the closed-loop pattern, and its HEC/AES-CMAC/RS reference functions for
the scoreboard math), then raising the frame sequence from the current
2-frame discovery-grant overlay to the full activation-to-O5 sequence in
`tb_xgspon_analyzer.sv`'s `two_onu_ds_word` function.
