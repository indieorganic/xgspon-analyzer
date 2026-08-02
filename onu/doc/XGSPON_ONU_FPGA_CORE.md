# XGS-PON ONU FPGA core

## Overview

`xgspon_onu_top` is the synthesizable MPSoC-facing counterpart of the Xcelium
`ONU_PL_top` model. Its external architecture matches the standalone OLT core:

- AXI4-Lite slave for configuration, status, and interrupts;
- 128-bit AXI4 master for upstream payload reads and downstream payload writes;
- asynchronous XPM FIFOs between the PS AXI clock and 311.04 MHz GTH clocks;
- 32-bit GT Wizard user-data interfaces; and
- differential GTH reference-clock and serial ports for an SFP connection.

## RTL structure

| File | Function |
|---|---|
| `xgspon_onu_top.sv` | MPSoC, DMA, CDC, PHY, and GTH integration |
| `xgspon_onu_regs.sv` | AXI4-Lite register bank |
| `xgspon_onu_tx_burst32.sv` | Response timing, preamble/delimiter, and upstream scrambling |
| `xgspon_onu_rx_deframer32.sv` | PSync acquisition, PSBd removal, SFC recovery, and downstream descrambling |
| `xgspon_onu_common.sv` | ONU wrappers around the shared OLT DMA/CDC/gearbox infrastructure |

The shared modules in `olt/rtl` are synthesizable common infrastructure and
must be added to the ONU Vivado project together with `onu/rtl`.

## Simulation-derived defaults

| Setting | Reset value |
|---|---:|
| Vendor-ID | `0x12345678` |
| Vendor-specific serial number | `0x12345678` |
| XGEM Port-ID | `0x1001` |
| ONU-ID | `0x3ff` (unassigned) |
| Alloc-ID | `0x3fff` (default) |
| Downstream payload size | 135432 bytes |
| Upstream payload size | 520 bytes |
| ONU response delay | 10800 TX clocks (34.72 us at 311.04 MHz) |
| Equalization delay | 0 clocks |
| PSync | `0xc5e51840fd59bb49` |
| Preamble | `0xbb521e2600000000`, four octets, 64 repeats |
| Delimiter | `0xa37670c900000000`, four octets |
| Upstream FEC profile bit | disabled |

Preamble and delimiter registers hold up to eight octets, MSB aligned, matching
the extended Burst_Profile implementation in the reference simulation.

## Register map

Registers are 32-bit little-endian. Start and reset bits are write-one pulses;
interrupt status is sticky and write-one-to-clear.

| Offset | Register | Description |
|---:|---|---|
| `0x000` | ID | `0x5847534e` (`XGSN`) |
| `0x004` | VERSION | `0x00010000` |
| `0x008` | CONTROL | enable, soft reset, upstream start, downstream receive start |
| `0x00c` | STATUS | DMA busy/done/error and downstream lock |
| `0x010` | IRQ_ENABLE | interrupt enable mask |
| `0x014` | IRQ_STATUS | sticky events/W1C |
| `0x020/024` | TX_ADDR | upstream source buffer |
| `0x028` | TX_LENGTH | upstream payload bytes |
| `0x030/034` | RX_ADDR | downstream destination buffer |
| `0x038` | RX_LENGTH | downstream DMA bytes |
| `0x040` | DS_FRAME_BYTES | downstream PHY payload bytes |
| `0x044` | VENDOR_ID | ONU vendor identity |
| `0x048` | VSSN | vendor-specific serial number |
| `0x04c` | ONU_ID_PORT | XGEM Port-ID bits 15:0, ONU-ID bits 25:16 |
| `0x050` | ALLOC_PROFILE | Alloc-ID bits 13:0, FEC bit 16 |
| `0x054` | RESPONSE_CYCLES | BWmap-to-response base delay |
| `0x058` | EQD_CYCLES | equalization delay |
| `0x05c` | CURRENT_SFC | recovered SFC low bits |
| `0x060/064` | PSYNC | PSync low/high words |
| `0x068/06c` | PREAMBLE | preamble low/high words |
| `0x070/074` | DELIMITER | delimiter low/high words |
| `0x078` | OVERHEAD_CTRL | repeat count, preamble length, delimiter length |

Software must configure static multi-bit fields while the relevant DMA
direction is idle. Each field crosses to the GTH user-clock domain through XPM
synchronizers.

## DMA and data flow

For downstream reception, software programs `RX_ADDR`, `RX_LENGTH`, and
`DS_FRAME_BYTES`, enables the core, and pulses downstream receive start. The ONU
searches continuously for PSync, removes the 24-byte PSBd, recovers SFC,
descrambles the PHY payload, packs it to 128 bits, and writes it to PS memory.

For upstream transmission, software places a complete upstream payload in PS
memory, programs `TX_ADDR` and `TX_LENGTH`, and pulses upstream start. When data
reaches the TX domain, the response timer applies `RESPONSE_CYCLES + EQD_CYCLES`,
then emits the configured preamble, delimiter, and SFC-seeded scrambled payload.

DMA addresses must be 16-byte aligned. Lengths may be unaligned; AXI byte
strobes describe the final partial beat. Bursts are incrementing, limited to 16
beats, and never cross a 4-KiB boundary.

## Xilinx IP integration

Add the generated `gtwizard_ultrascale_0_onu_top` example design configured for
one 10.3125 Gb/s GTH channel, a 155.52 MHz differential reference clock, and
32-bit TX/RX user interfaces. Regenerate the output products for the Vivado
release used by the FPGA build. Add the XPM library for asynchronous FIFOs and
CDC synchronizers.

Connect AXI4-Lite to an MPSoC HPM master and the 128-bit AXI4 master to an HP or
HPC port through SmartConnect. Connect `irq` to a PL-to-PS interrupt. Software
must handle cache maintenance unless the memory path is coherent.

## Standalone Xcelium regression

Run:

```bash
cd /data/xgspon/onu/sim
./run_xcelium.sh
```

The self-checking test verifies register defaults, AXI4-Lite access, 128-bit
read/write DMA, PSync and SFC recovery, downstream descrambling, upstream
response scheduling, preamble/delimiter generation, upstream scrambling, and
interrupt behavior. Behavioral models replace only generated Xilinx IP.

## Current boundary

The core implements the synthesizable memory transport and physical framing
boundary. As with the first OLT hardware core, the full simulation's PLOAM
security, activation-state decisions, BWmap parsing, XGEM filtering, T-CONT DBA,
and RS FEC blocks remain insertion points. Their software-visible identity,
timing, allocation, port, and profile settings are already represented in the
register bank, allowing those engines to be connected without changing the
MPSoC or GTH top-level interfaces.
