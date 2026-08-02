# Two-ONU XGS-PON Xcelium Simulation

## Purpose

This document describes the two-ONU implementation and self-checking regression
in:

```text
/data/analyzer/sim/srcs/rtl/xil_defaultlib/tb_xgspon_analyzer.sv
```

The test models one OLT and two independently identified ONUs. Downstream data
is broadcast to both ONUs, while their scheduled upstream bursts share one
OLT receiver. The frame interpretation follows the relevant activation,
downstream framing, BWmap, and upstream burst behavior in ITU-T G.9807.1.

## Running the regression

```bash
cd /data/analyzer/sim
source /home/harry/xc2307.env
./tb_xgspon_analyzer.sh
```

A passing run ends with:

```text
============================================================
TEST PASSED: DS ONU1/ONU2=10/10 frames, US bursts=15
============================================================
END-TO-END XGEM PASSED: ONU1/ONU2=20/20 packets, 20 rejected at each ONU
```

The runtime report is written to
`/data/xgspon/xcelium/simulate.log`.

## Topology

```text
                           +--> ONU1 PL --+
OLT PL === DS broadcast ===|             |=== burst mux ===> OLT PL
                           +--> ONU2 PL --+
```

Both ONUs receive the same OLT downstream GTH signal. Each ONU has its own GTH
transmitter, AXI stimulus source, clocks, resets, downstream output monitor,
and activation state.

The upstream optical-combiner model selects the ONU whose PHY burst-valid
window is active. It reports an error if both windows overlap. ONU2 selection
is retained for 16 `gtwiz_clk` cycles after valid deasserts so the simulated GTH
pipeline can drain the serialized burst tail before the medium returns to
ONU1.

## ONU identity

`ONU_PL_top` now exposes these parameters and passes them to
`onu_ploam_engine`:

| Parameter | Default |
|---|---:|
| `ONU_VENDOR_ID` | `0x12345678` |
| `ONU_VSSN` | `0x12345678` |

The test instances are:

| ONU | Vendor ID | VSSN | Assigned ONU-ID | Default Alloc-ID |
|---|---:|---:|---:|---:|
| ONU1 | `0x12345678` | `0x12345678` | `0x333` | `0x333` |
| ONU2 | `0x12345678` | `0x87654321` | `0x334` | `0x334` |

The distinct VSSN prevents the broadcast Assign ONU-ID message for ONU2 from
being accepted by ONU1.

## Downstream frames

The source reads ten 135,432-byte frames from:

```text
/data/XGS-PON_analyzer/xgspon_analyzer/tb/ds_frame.hex
```

Each frame contains a 116-byte header:

```text
4-byte HLend + (8 * 8-byte allocations) + 48-byte PLOAMd
```

The testbench overlays selected header words before transmission and places the
actual transmitted words into two independent golden queues. Both ONU
scoreboards check the 29 header words exported by `onu_xgem_filter`, including
data, `TKEEP`, `TLAST`, and frame count.

### HLend and BWmap HEC

After applying all header overlays, the transmitter recomputes the 13-bit HEC
for the 32-bit HLend and all eight 64-bit BWmap allocation structures. The
implementation follows G.9807.1 Annex C.A:

```text
g(x) = x^12 + x^10 + x^8 + x^5 + x^4 + x^3 + 1
HEC  = 12-bit BCH remainder + one even-parity bit
```

For HLend, the 19-bit protected field is prepended with 32 zero bits before the
BCH calculation. The encoder is checked at simulation startup against the
published Annex C.A 32-bit and 64-bit known-answer vectors.

Each ONU monitor independently recalculates and validates one HLend plus eight
allocation HECs per frame. A complete ten-frame run therefore checks 90
protected structures on each ONU receive path.

### Complete downstream PSBd overhead channel

The OLT now constructs all three 8-byte structures in the 24-byte downstream
physical synchronization block defined by G.9807.1 clause C.10.1.1.1:

```text
PSync || SFC structure || OC structure
```

The 51-bit operation-control body is populated as:

```text
PIT[7:0] || PON-ID[31:0] || R || C || TOL[8:0]
```

The default XGS-PON values are PIT `0x0c` (RE=0, ODN class N1, downstream FEC
enabled, protocol flag set, unspecified link type), PON-ID `0x12345678`,
R/C both zero, and TOL `0x1ff` (launch-power reporting unsupported). PIT,
PON-ID, and TOL are parameters of `olt_PHY_encap`.

Both the SFC and OC structures receive their BCH(63,12,2) remainder and even
parity bit before the standard fixed `0x0f0f0f0f0f0f0f0f` PSBd scrambling
pattern is applied. Each ONU removes that pattern, extracts the complete OC
body, independently verifies its HEC, and provides an `oc_valid` indication.
The regression checks the recovered body and HEC at both ONUs for every
supplied downstream frame.

### Downstream PLOAM MIC

The transmitter replaces the final eight bytes of every 48-byte PLOAMd message
with the G.9807.1 message integrity check:

```text
PLOAM-MIC = MSB64(AES-CMAC(PLOAM_IK, 0x01 || PLOAM octets 1-40))
```

The activation messages use the default 128-bit PLOAM integrity key
`0x55555555555555555555555555555555`. The simulation reference model includes
AES-128 encryption, CMAC subkey generation, the 41-byte downstream message
construction, CMAC padding, and 64-bit truncation.

At startup, the cryptographic implementation is checked against the FIPS-197
AES-128 known-answer vector and the downstream PLOAM MIC vector in G.9807.1
Appendix C.IV.8. Each ONU scoreboard independently collects PLOAM octets 1-40,
recalculates the MIC, and compares both received MIC words. Ten messages are
validated on each ONU path.

### Dynamic security-key lifecycle

`xgspon_security_context` implements the per-ONU key hierarchy and state from
G.9807.1 clause C.15:

```text
MSK      = AES-CMAC(0x55 repeated 16 times, Registration_ID)
SK       = AES-CMAC(MSK, Serial_Number || PON-TAG || "SessionK")
PLOAM_IK = AES-CMAC(SK, "PLOAMIntegrtyKey")
KEK      = AES-CMAC(SK, "KeyEncryptionKey")
```

The deliberately misspelled `PLOAMIntegrtyKey` label follows formula C.15-5.
A secure-authentication MSK can alternatively enter the same SK derivation
path. The regression checks SK, PLOAM_IK, and KEK against the published
C.IV.7 vector.

Pending PLOAM keys have independent transmit and receive commit controls, so
the default `0x55` integrity key remains active until the applicable switching
point. Downstream unicast and broadcast PLOAM flows maintain independent
expected sequence numbers and reject zero, duplicate, or out-of-order values.
Sequence counters wrap from 255 to 1.

Separate unicast and broadcast data-key rings each contain key indices 1 and
2. Installation enables receive-side selection; confirmation independently
enables transmit-side selection. Both indices can remain valid during a key
transition. Direction-specific outputs select the AES-128 key for downstream
decryption and upstream encryption; index 0 is unencrypted and index 3 is
reserved.

### Activation overlays

| Frame | PLOAM operation |
|---:|---|
| 1 | Assign ONU-ID `0x333` to ONU1 |
| 2 | Ranging Time for ONU1 |
| 3 | Assign ONU-ID `0x334` to ONU2 |
| 4 | Ranging Time for ONU2 |

Both ranging messages use control `0x01` and equalization delay `0x0000C8B3`.

### Two-ONU BWmap

Frames 5 through 10 contain two allocation structures:

| ONU | Alloc-ID | StartTime | GrantSize | Payload bytes |
|---|---:|---:|---:|---:|
| ONU1 | `0x333` | `0x0004` | 32 | 512 |
| ONU2 | `0x334` | `0x0040` | 32 | 512 |

The separate StartTimes make the upstream bursts non-overlapping. Existing
frames 3 and 4 also schedule three earlier ONU1 bursts, so the complete
regression expects:

```text
3 initial ONU1 bursts + (6 frames * 2 ONU bursts) = 15 bursts
```

### Complete allocation attributes and BurstProfile selection

The corrected 64-bit allocation is decoded before ONU admission. Alloc-ID,
DBRu, PLOAMu, StartTime, GrantSize, FWI, and BurstProfile remain associated
through the scheduler FIFO and are latched together at `us_fire`. GrantSize is
converted from 16-byte allocation units to 32-bit words; one word is reserved
for DBRu and twelve words for PLOAMu. Undersized, zero-sized, or reserved
`StartTime == 0xffff` allocations are rejected.

The two-bit BurstProfile field in allocation bits `[14:13]` selects the
versioned FEC, preamble, and delimiter configuration for the complete burst.
The other attributes are retained as `active_alloc_id`, `active_dbru`,
`active_ploamu`, `active_start_time`, `active_grant_size`, `active_fwi`, and
`active_payload_words`.

Allocation admission depends on activation state:

- O2-3 accepts only default Alloc-ID `0x3fff` serial-number opportunities with
  PLOAMu set and DBRu clear.
- O4 accepts only PLOAMu ranging opportunities directed to the assigned ONU-ID.
- O5 accepts only provisioned Alloc-IDs and permits normal DBRu/PLOAMu flags.

The dual-grant frames deliberately request different profiles:

| ONU | BurstProfile | Number of checked grants |
|---|---:|---:|
| ONU1 | 1 | 6 |
| ONU2 | 2 | 6 |

The scheduler checker verifies the profile and StartTime together at every
grant event.

Frames 5 and 6 broadcast 10G Burst_Profile messages for indices 1 and 2.
`onu_ploam_engine` decodes the version, FEC indication, delimiter length/value,
preamble length/repeat count, and preamble pattern, then transfers a 152-bit
profile update into the ONU transmit clock domain. Each ONU maintains four
versioned profile-table entries.

The OLT parses the same messages in `SOP_engine`. When a scheduled grant fires,
its selected delimiter, FEC flag, and GrantSize cross into the receive clock
domain as one context. The regression programs:

| Profile | Version | FEC | Delimiter | Preamble | Repeat |
|---:|---:|:---:|---:|---:|---:|
| 1 | 1 | On | `0xD122334455667788` | `0x1122334455667788` | 8 |
| 2 | 1 | On | `0xE155667788` | `0xAABBCCDDEE` | 10 |

Final assertions require both ONUs and the OLT to hold identical versioned
entries. The serial burst checks demonstrate that the selected preamble,
delimiter, and FEC behavior are applied without changing recovered payloads.
Patterns are stored MSB-aligned in 64-bit entries. The 32-bit PHY interface
serializes lengths above four octets as two words and marks the valid octets of
the final word with `TKEEP`.

### Upstream FEC

Profiles 1 through 3 select upstream FEC; profile 0 retains the non-FEC
activation behavior. `onu_PHY_encap` latches this decision as
`active_fec_enabled` together with `active_burst_profile`.

The simulation implements the 10G upstream RS(248,216) encoder
specified by G.9807.1 clauses C.10.1.3.2 and Annex C.B:

```text
216 data bytes + 32 parity bytes = 248-byte codeword
GF(2^8) primitive polynomial = x^8 + x^4 + x^3 + x^2 + 1
Generator roots = alpha^0 through alpha^31
```

At startup, the encoder is checked against the published Appendix C.IV.1
216-byte incrementing-data vector and its 32 parity bytes.

Each 520-byte simulated FS burst is divided into:

```text
216-byte full block
216-byte full block
88-byte shortened final block
```

The shortened block is encoded as if 128 zero symbols were prepended, with
those padding symbols omitted from transmission. `xgspon_rs_encoder32` is in
the physical transmit path before the burst scrambler. Profiles 1 through 3
insert eight parity words after each data block; profile 0 bypasses the encoder.

BurstProfile and GrantSize travel together through the OLT scheduler CDC. For
FEC-enabled grants, `olt_bit_aligner` receives 616 bytes rather than 520 bytes.
After descrambling, `xgspon_rs_decoder32` removes the three parity regions and
restores the original 130-word AXI burst.

`xgspon_rs_symbol_corrector` provides the complete errors-only correction
algorithm for a captured full or shortened codeword:

1. Evaluate all 32 syndromes at roots alpha^0 through alpha^31.
2. Use Berlekamp-Massey to construct the error-locator polynomial.
3. Chien-search only positions present in the transmitted shortened codeword.
4. Form the error evaluator and apply Forney magnitudes at each located root.
5. Recompute all syndromes and expose corrected data only when they are zero.

The locator degree and root count are bounded to 16. Failed root searches,
zero derivatives, over-limit patterns, or non-zero post-correction syndromes
return the original codeword with `uncorrectable` asserted.

The testbench compares every physical parity word against its independent
standards reference. Six FEC-enabled grants per ONU exercise 36 codewords and
288 transmitted parity words, including twelve shortened final codewords. The
existing OLT payload scoreboard then verifies all 15 recovered bursts.
Directed injection adds 16 errors across data and parity in both a full and
shortened codeword and requires exact reconstruction; a 17-error vector must
be rejected.

### Upstream scrambling preload

The regression validates the burst-synchronous preload relationship from
G.9807.1 clause C.10.1.4.2. At every `us_fire`, the transmitting ONU's recovered
51-bit downstream superframe counter is compared with the OLT counter for the
corresponding frame. The complete 58-bit reference preload is:

```text
{ SFC[50:0], 7'b1111111 }
```

The serial datapath now uses this preload. Raw ONU FS data is buffered first and
scrambled inside `onu_PHY_encap` only when its BWmap grant fires. This ensures
the recovered SFC belongs to the burst being transmitted rather than to the
earlier time at which software filled the payload FIFO. A two-stage synchronizer
brings the stable recovered SFC into the ONU transmit clock domain.

The first payload word is prefetched through the registered scrambler during the
delimiter cycle, avoiding a word gap on the serial interface. At the OLT,
`rx_sop` is aligned with the first valid word from `olt_bit_aligner` and reloads
the descrambler from the current OLT SFC.

The common scrambler and descrambler preload ordering was corrected to place the
51-bit SFC in the most-significant positions and seven ones in the
least-significant positions. All 15 scheduled bursts pass the end-to-end data
scoreboard, and the test requires the SFC to change across downstream frames.
Multiple ONU bursts in one PHY frame therefore use the same preload, while
bursts in later PHY frames use a new preload.

## Upstream data checking

Each grant carries 32 GrantSize units plus the modeled four-byte header and
four-byte trailer:

```text
(32 * 16 bytes) + 8 bytes = 520 bytes = 130 AXI words
```

The deterministic source patterns distinguish the transmitters:

| ONU | AXI word pattern |
|---|---|
| ONU1 | `0x00000000` through `0x00000081` |
| ONU2 | `0x20000000` through `0x20000081` |

The OLT-side scoreboard checks every word, `TKEEP`, and `TLAST`. Independent
`us_fire` counters verify that every scheduled opportunity produces a received
burst. A bounded completion wait allows the final frame's grants to execute
after its downstream header has already been checked.

### Dual-burst ownership and timing checks

The scheduler monitors now validate each transmission opportunity at
`onu_PHY_encap.us_fire`:

| Check | Expected result |
|---|---|
| ONU1 activation traffic | Exactly 3 initial bursts |
| ONU1 dual-frame traffic | Exactly 6 grants at StartTime `0x0004` |
| ONU2 dual-frame traffic | Exactly 6 grants at StartTime `0x0040` |
| Grant ordering | ONU1 followed by ONU2 in every dual-grant frame |
| Shared-medium overlap | No simultaneous PHY burst-valid windows |

StartTime is checked at the point where the corresponding entry leaves the
ONU PHY BWmap FIFO, tying the assertion directly to the scheduler event rather
than an approximate testbench delay.

### Exact upstream timing checks

The regression records every downstream PHY-frame start independently in each
ONU transmit-clock domain. When a BWmap entry fires, its four-frame scheduler
tag selects the matching timestamp and the checker requires the cycle count to
equal:

```text
TEqD cycles + (StartTime * 4) - 1
```

`TEqD` is the modeled `BW_TREQ + EqD` interval. StartTime counts 16-byte
blocks, or four 32-bit clocks; the final minus-one accounts for the scheduler's
registered AXI presentation. This check covers all 15 upstream opportunities,
including the activation traffic and both grants in every dual-ONU frame.

The test also converts the 34–36 us ONU response requirement to the 311.04 MHz
clock domain and requires `BW_TREQ` to be between 10,576 and 11,197 cycles.
The configured 10,800 cycles correspond to approximately 34.72 us.

### MAC-generated BCDR SOP

The OLT no longer relies on an upstream SOP signal from either ONU. Its MAC
parses each transmitted BWmap, schedules the receive opportunity from TEqD and
StartTime, and generates the BCDR `sop` pulse locally.

XAPP1252 requires `sop` to be asserted immediately after valid preamble bits
are known to be arriving at the GTH/GTY input and warns that it must never be
asserted before valid preamble. The raw BWmap scheduling event precedes the
modeled ONU preamble by two 311.04 MHz MAC clocks, so `SOP_engine` delays the
event by exactly two clocks. Grant size, FEC enable, and delimiter metadata are
captured at the original scheduling event and remain aligned with the delayed
SOP.

StartTime zero is handled as the first scheduling block rather than wrapping
to `0xffff`. This permits BWmap-scheduled discovery and ranging receive windows
without an ONU-generated sideband SOP.

The regression requires every MAC-generated pulse to occur exactly two clocks
after its BWmap event. The supplied frames contain 20 scheduled receive
windows; 15 belong to the two instantiated ONUs and are additionally required
to coincide with a valid modeled preamble. The other five windows represent
Alloc-IDs whose ONUs are not instantiated.

### Upstream PLOAM construction

`xgspon_ploamu_builder` constructs the complete 48-byte upstream PLOAM message
defined by G.9807.1 clause C.11.3.4. It currently supports:

| Message | Type | Constructed content |
|---|---:|---|
| Serial_Number_ONU | `0x01` | Unassigned ONU-ID, zero SeqNo, Vendor_ID, VSSN, random delay, and XGS-PON rate capability |
| Registration | `0x02` | Assigned ONU-ID, repeated Request_Registration SeqNo, and 36-byte Registration_ID |
| Acknowledgement | `0x09` | Assigned ONU-ID, repeated SeqNo, completion code, and zero padding |

For every message, octets 41–48 contain the most-significant 64 bits of
AES-128 CMAC over `0x02 || PLOAM_CONTENT`, where `0x02` is the upstream
direction code. The integrity key is an input so activation messages can use
the default `0x55` key while operational acknowledgements can use an
ONU-specific derived key.

The regression reconstructs all three messages independently and checks every
content and MIC bit. It uses the default integrity key for the activation
vectors.

### Dynamic preamble and delimiter

The profile selected by each BWmap allocation now controls the physical
upstream overhead for the complete burst:

- ONU transmission uses the selected preamble pattern, repeat count, and
  preamble length.
- ONU delimiter transmission uses the selected delimiter pattern and length.
- Lengths of one through three octets produce the corresponding MSB-aligned
  `TKEEP`; four-octet patterns use all lanes. Lengths five through eight emit
  a full first word and a second word with the corresponding `TKEEP`.
- The OLT snapshots delimiter pattern and length with grant size and FEC state
  at the BWmap scheduling event.
- The receive bit aligner masks unused delimiter octets while searching, so it
  uses the selected profile rather than the fixed default delimiter.

The physical monitor checks all 408 transmitted preamble words and all 21
delimiter words against the profile selected for that burst. Profile 1
produces eight repetitions of the eight-octet `0x1122334455667788`; profile 2
produces ten repetitions of the five-octet `0xaabbccddee`. Their separately
configured eight- and five-octet delimiters are checked at both ONU
transmitters and carried to the OLT receiver.

### T-CONT queues and dynamic bandwidth allocation

`onu_tcont_queues` provides four independent 32-bit AXI traffic queues. Each
enqueue carries a T-CONT index, and each queue maintains independent read/write
pointers and a 16-bit occupancy report. A grant selects one T-CONT and a
maximum word count; dequeue stops at the requested grant boundary or the
queued packet boundary without consuming traffic from another T-CONT.

`olt_dba_allocator` consumes one occupancy report at a time and produces the
corresponding BWmap allocation fields:

```text
GrantSize = min(ceil(occupancy bytes / 16), 32)
next StartTime = previous StartTime + GrantSize + 4 guard units
```

The maximum grant and guard interval are parameters. `frame_start` resets the
StartTime cursor for a new upstream frame, and the report's Alloc-ID and
BurstProfile are preserved in the generated grant.

The regression queues two words for T-CONT0 and three words for T-CONT1,
grants only two words from T-CONT1, and requires T-CONT0 to remain untouched.

The two-ONU system regression also closes the report/grant loop. Independent
ONU1 and ONU2 T-CONT queues expose their real word occupancies to an
`olt_dba_allocator`. The allocator starts at StartTime 4, rounds demand into
16-byte GrantSize units, caps each allocation at 32 units, and inserts the
resulting Alloc-ID `0x333` and `0x334` structures into the transmitted BWmap.
The generated allocation is reused for the six operational frames so the
downstream source remains continuous.

Each ONU-side queue observes the allocation only after it has crossed the
downstream physical path, passed HEC/framing decode, and been admitted by that
ONU's Alloc-ID manager in O5. The accepted GrantSize is converted to 32-bit
words and releases only the T-CONT selected by the Alloc-ID. The regression
counts dequeue activity at both ONUs while the existing upstream scoreboard
continues to require all 15 physical bursts without collision or data error.
It then verifies that 100-byte and 1000-byte reports become 7-unit and capped
32-unit grants at non-overlapping StartTimes 0 and 11.

At the OLT output, the first payload word identifies the burst owner
(`0x0.......` for ONU1 and `0x2.......` for ONU2). The checker groups the 12
post-activation bursts into six frames and requires exactly two bursts per
frame in ONU1/ONU2 order. A successful run reports each completed pair:

```text
US FRAME CHECKER: dual-grant frame 1 received ONU1 then ONU2
...
US FRAME CHECKER: dual-grant frame 6 received ONU1 then ONU2
```

### ONU activation and ranging state machine

`onu_activation_fsm` implements the ONU activation cycle described by
G.9807.1 clause C.12:

| State | Implemented behavior |
|---|---|
| O1.1 Off-Sync | Wait for downstream synchronization |
| O1.2 Profile Learning | Wait for the downstream profile before activation |
| O2-3 Serial Number | Open a quiet activation window and transmit only on a serial-number grant |
| O4 Ranging | Retain the assigned ONU-ID, open a quiet window, and transmit Registration only on a ranging grant |
| O5 Operation | Enable normal scheduled upstream transmission |
| O6 Intermittent LODS | Suppress upstream traffic while attempting downstream resynchronization |
| O7 Emergency Stop | Clear the ONU-ID and remain silent until explicitly enabled |

An `Assign_ONU-ID` event captures the assigned 10-bit ONU-ID and advances the
ONU to ranging. An absolute `Ranging_Time` event completes activation and
enters O5. TO1 expiry returns ranging to serial-number acquisition and clears
the ONU-ID. Downstream recovery during O6 returns directly to O5; TO2 expiry
instead restarts at O1. Deactivation, disable, and loss-of-downstream-sync
transitions suppress upstream traffic as required.

The state machine exposes separate request pulses for Serial_Number_ONU and
Registration construction. `upstream_allowed` is asserted only for those
grant-qualified activation responses or while the ONU is operational.

The self-checking test traverses reset through O5, verifies both activation
grant gates and quiet-window states, exercises TO1 retry and reassignment,
checks both O6 recovery and TO2 expiry, and verifies O7 disable/enable behavior.

Each `ONU_PL_top` now instantiates this controller in its upstream MAC clock
domain. Downstream GTH lock supplies the synchronization level, and a valid
decoded PSBd OC latches profile learning. The existing PLOAM decoder supplies
accepted `Assign_ONU-ID`, `Ranging_Time`, and deactivation events after their
clock-domain crossings.

Before O5, only a serial-number discovery allocation or a directed ranging
allocation is forwarded from the decoded BWmap to the upstream scheduler.
Once O5 is reached, only allocations admitted by the ONU's provisioned
Alloc-ID table are forwarded. All other upstream opportunities are consumed
without scheduling a burst. The regression requires the two actual ONU
instances to finish in O5 with ONU-IDs `0x333` and `0x334`, respectively, while
preserving the expected 15-burst schedule.

### XGEM Port-ID filtering

`onu_xgem_port_filter` accepts packetized downstream XGEM frames on a 32-bit
AXI stream. Its runtime provisioning interface adds or removes 16-bit XGEM
Port-IDs from an eight-entry table; the table depth is configurable. Port-ID
`0xffff` is treated as the downstream broadcast Port-ID and is accepted
without consuming a provisioning-table entry.

The filter buffers a complete packet before releasing any word. It validates:

- Both words of the 64-bit XGEM header are present.
- The header uses the Annex C.A 12-bit BCH remainder and even-parity HEC.
- AXI `TKEEP` is contiguous and full on every non-final word.
- The bytes received through `TLAST` equal the eight-byte header plus PLI.
- The packet fits in the configured frame buffer.

Well-formed packets for provisioned or broadcast Port-IDs are replayed
unchanged with their original `TKEEP` and `TLAST`. Well-formed packets for
other Port-IDs are discarded and reported as rejected. Bad HEC, truncated
headers, invalid keep masks, buffer overflow, and PLI/length mismatches are
discarded and reported separately as malformed.

The regression provisions Port-ID `0x1234`, verifies that it and broadcast
Port-ID `0xffff` pass bit-for-bit, verifies rejection of unprovisioned
Port-ID `0x5678`, and checks that both a corrupt HEC and a PLI/TLAST mismatch
produce no output.

### End-to-end downstream XGEM traffic

The OLT downstream stimulus now places four complete XGEM packets in the FS
payload of every physical frame. The ONU downstream framing engine recognizes
the two-word XGEM header, extracts the 14-bit Payload Length Indicator (PLI),
and generates AXI `TLAST` and the final-word `TKEEP` at the indicated packet
boundary. The Last Fragment (LF) bit terminates XGEM packet extraction for the
current FS payload.

Each ONU has an independently provisioned default Port-ID:

| Destination | Port-ID | Expected result |
|---|---:|---|
| ONU1 unicast | `0x1001` | ONU1 accepts; ONU2 rejects |
| ONU2 unicast | `0x1002` | ONU2 accepts; ONU1 rejects |
| Unprovisioned | `0x2222` | Both ONUs reject |
| Broadcast | `0xffff` | Both ONUs accept |

The testbench constructs valid HEC fields and distinct four-byte payloads for
all four packets. Per-ONU scoreboards compare every accepted header and payload
word, `TKEEP`, and `TLAST`. Across ten downstream frames, each ONU must accept
20 packets (its ten unicasts and ten broadcasts), reject 20 packets, and
report no malformed packets.

A FIFO separates the framing engine from the filtering/replay path. This lets
the filter backpressure packets while it validates and buffers them without
stalling the legacy downstream header monitor that shares the framing-engine
output.

## Pass criteria

The regression passes only when:

```text
ONU1 DS errors/frames == 0 / 10
ONU2 DS errors/frames == 0 / 10
US data errors        == 0
US scheduling errors  == 0
US collisions         == 0
US scheduled bursts   == 15
US received bursts    == 15
ONU1 scheduled bursts == 9
ONU2 scheduled bursts == 6
Dual-frame bursts     == 12
ONU1 HEC checks       == 90
ONU2 HEC checks       == 90
ONU1 PLOAM MIC checks == 10
ONU2 PLOAM MIC checks == 10
ONU1 profile checks   == 6 at profile 1
ONU2 profile checks   == 6 at profile 2
Upstream FEC checks   == 36 RS codewords
RS error injection   == full/shortened 16-symbol correction; 17 rejected
Exact timing checks  == 15 grants
MAC-generated SOP    == 20 scheduled / 15 preamble-aligned pulses
Upstream PLOAM       == 3 message formats with valid MIC
Dynamic overhead     == 408 preamble words / 15 delimiters
T-CONT/DBA           == independent queues and 2 dynamic grants
Integrated T-CONT/DBA == 2 occupancy reports/grants inserted; both ONUs dequeue
Activation FSM       == O1/O2-3/O4/O5/O6/O7 transitions passed
Activation integrated == ONU1/ONU2 in O5 with ONU-IDs 0x333/0x334
XGEM Port filtering  == provisioned/broadcast pass; rejected/malformed drop
DS HEC correction    == PSBd/HLend/BWmap/XGEM 1-2 bit correction; 3 bit reject/recovery
Security lifecycle   == C.IV.7 derivation, replay rejection, TX/RX switching, two key indices
End-to-end XGEM      == 20 accepted / 20 rejected at each ONU, no errors
PSBd OC              == complete body and valid HEC at both ONUs
```

Downstream monitors stop after ten frames because `olt_PHY_encap` models a
continuously transmitting OLT and begins another physical frame after the last
file-supplied frame.

## Model limitations

- Downstream HEC validation and two-bit correction are implemented in ONU RTL.
  PSBd OC and HLend are corrected before profile/framing decisions, BWmap is
  corrected before clock-domain transfer and scheduling, and XGEM headers are
  corrected before Port-ID/PLI validation. Ambiguous or over-limit syndromes
  are dropped; HLend and XGEM state machines recover at the next boundary.
- The upstream combiner is a simulation mux, not an analog optical model.
- The security context selects direction-specific data encryption keys. The
  AES-CTR XGEM payload transformation and SFC/IFC counter construction remain
  datapath integration work.
- BurstProfile indices and upstream RS parity generation are implemented in
  the simulation reference path.
- The receive-side `xgspon_rs_symbol_corrector` implements all 32 syndromes,
  Berlekamp-Massey error-locator construction, a transmitted-position Chien
  search, and Forney magnitude evaluation over GF(256). It supports the full
  16-symbol correction capability for both 248-byte and shortened 120-byte
  codewords. A final syndrome pass prevents failed or over-limit decoding from
  exposing a miscorrection. The regression requires exact reconstruction with
  16 distributed data/parity errors in both codeword forms and explicit
  rejection of a 17-error full codeword.
- The integrated T-CONT/DBA regression verifies queue occupancy, OLT grant
  construction, BWmap transmission, ONU Alloc-ID admission, and selected queue
  dequeue. The legacy upstream PHY payload generator remains in parallel so
  the established FEC/scrambling reference stream is unchanged; replacing
  that source with the selected T-CONT stream is the remaining payload-mux
  integration step.
- Activation state, ONU-ID assignment, ranging completion, and BWmap
  permission gating are integrated end to end. The upstream activation message
  bytes still come from the external ONU payload stimulus; selecting the
  Serial_Number_ONU or Registration builder output automatically from the
  corresponding request pulse remains MAC payload-mux work.
- End-to-end XGEM traffic currently uses one four-byte payload per test packet.
  XGEM fragmentation/reassembly, encryption, and payloads spanning multiple
  downstream physical frames are not modeled.
- Upstream scrambling uses a fixed seed.
- Only ONU2 needs an explicit mux hold because ONU1 is the default idle source
  in this two-input simulation model.
