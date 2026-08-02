# XGS-PON OLT FPGA core

## Scope

`xgspon_olt_top` is a synthesizable integration core intended for an AMD/Xilinx
Zynq UltraScale+ MPSoC design such as the KR260. It replaces the simulation
top's PS-facing 32-bit AXI-Stream ports with:

- one AXI4-Lite slave for configuration and status;
- one 128-bit AXI4 master for downstream reads and upstream writes; and
- one Xilinx GTH example-design wrapper for the 10.3125 Gb/s serial link.

The core retains the simulation data ordering: bit zero is earliest on the
32-bit GTH user-data interface, downstream payloads use the
`x^58 + x^39 + 1` additive scrambler, and the upstream path performs delimiter
alignment before applying the same self-synchronizing operation.

## RTL files

| File | Purpose |
|---|---|
| `xgspon_olt_top.sv` | MPSoC-facing integration and clock-domain boundaries |
| `xgspon_olt_regs.sv` | AXI4-Lite control/status and profile table |
| `xgspon_olt_dma128.sv` | 128-bit AXI4 MM2S and S2MM engines |
| `xgspon_axis_async_fifo.sv` | XPM asynchronous AXI-Stream FIFO wrapper |
| `xgspon_axis128_to_axis32.sv` | Downstream width conversion |
| `xgspon_axis32_to_axis128.sv` | Upstream width conversion |
| `xgspon_olt_tx_framer32.sv` | PSBd construction and downstream scrambling |
| `xgspon_olt_rx_aligner32.sv` | One-to-eight-octet burst delimiter alignment |
| `xgspon_scrambler32.sv` | Backpressure-safe upstream descrambler |

## External Xilinx IP

The design deliberately does not copy generated transceiver RTL. Add the
existing `gtwizard_ultrascale_0_olt_top` example design and all files generated
for its GT Wizard instance to the Vivado project. Its required configuration is
the same as the simulation:

- one GTH channel;
- 155.52 MHz differential reference clock;
- 32-bit TX and RX user-data interfaces;
- 311.04 MHz `tx_usrclk2` and `rx_usrclk2`; and
- XAPP1252 BCDR logic with `sop_in` enabled.

Also enable the Xilinx Parameterized Macro library. The two clock-domain FIFOs
instantiate `xpm_fifo_axis` in independent-clock mode.

The GT Wizard output products must be regenerated for the Vivado release used
to build the FPGA image. Do not package the simulation model as production IP.

## Top-level clocks and interfaces

`axi_aclk` clocks AXI4-Lite, AXI4 DMA, and the PS-memory side of both asynchronous
FIFOs. It should be connected to an MPSoC PL clock suitable for the selected HP
or HPC port. `gtwiz_reset_clk` is the GT Wizard free-running reset clock. The
GTH wrapper generates the independent 311.04 MHz TX and RX user clocks.

The AXI4 master uses 16-byte beats, incrementing bursts, and at most 16 beats
per burst. DMA addresses must be 16-byte aligned; final partial beats use AXI
byte strobes, so byte lengths need not be aligned. Connect the
master through SmartConnect to an MPSoC HP/HPC slave port. Cache attributes are
set to normal non-coherent bufferable memory (`AxCACHE=0011`); software must
perform cache maintenance unless the system interconnect makes the buffers
coherent.

## DMA operation

For downstream transmission:

1. Place a complete downstream PHY payload in contiguous PS memory. The core
   adds PSync, SFC, OC, and payload scrambling.
2. Program `TX_ADDR` and `TX_LENGTH`.
3. Set `CONTROL.ENABLE` and pulse `CONTROL.TX_START`.
4. Wait for `STATUS.TX_DONE` or the corresponding interrupt.

For upstream reception:

1. Allocate a 16-byte-aligned destination buffer.
2. Program `RX_ADDR`, `RX_LENGTH`, and the selected delimiter (profile zero is
   used by the current manual receive arm path).
3. Pulse `CONTROL.RX_START` before the scheduled burst. This both arms the DMA
   and generates the BCDR SOP request.
4. Wait for `STATUS.RX_DONE`.

The descriptor registers are single-descriptor registers. A start while its
direction is busy is ignored. Read and write channels can operate concurrently.
An alignment error or non-OKAY AXI response sets the sticky DMA error status.

## AXI4-Lite register map

All registers are 32 bits and little-endian. `TX_START`, `RX_START`, and
`SOFT_RESET` are write-one pulses. Interrupt status is write-one-to-clear.

| Offset | Name | Reset value | Description |
|---:|---|---:|---|
| `0x000` | ID | `0x5847534f` | ASCII `XGSO` |
| `0x004` | VERSION | `0x00010000` | Version 1.0 |
| `0x008` | CONTROL | `0` | bit 0 enable, bit 1 soft reset, bit 2 TX start, bit 3 RX start |
| `0x00c` | STATUS | — | busy/done/error, GT reset, and RX lock state |
| `0x010` | IRQ_ENABLE | `0` | Interrupt mask |
| `0x014` | IRQ_STATUS | `0` | Sticky event status/W1C |
| `0x020/024` | TX_ADDR LO/HI | `0` | Downstream source address |
| `0x028` | TX_LENGTH | `135432` | Downstream payload bytes |
| `0x030/034` | RX_ADDR LO/HI | `0` | Upstream destination address |
| `0x038` | RX_LENGTH | `520` | Expected upstream payload bytes |
| `0x040` | FRAME_BYTES | `135432` | Simulation FS frame size/reference |
| `0x044/048` | PSYNC LO/HI | `0xfd59bb49 / 0xc5e51840` | Downstream PSync |
| `0x04c` | OC_PIT_TOL | `0x0001ff0c` | PIT in bits 7:0, TOL in bits 16:8 |
| `0x050` | OC_PON_ID | `0x12345678` | PON identifier |
| `0x054/058` | SFC LO/HI | `0` | SFC initial value; reads return current SFC |
| `0x05c` | GRANT_TEQD | `0x00c80020` | default GrantSize and TEqD cycles |
| `0x080+n*0x10` | PROFILEn_DELIM_LO | `0` | Delimiter bits 31:0 |
| `0x084+n*0x10` | PROFILEn_DELIM_HI | `0xa37670c9` | Delimiter bits 63:32 |
| `0x088+n*0x10` | PROFILEn_CTRL | profile dependent | length bits 3:0, FEC bit 8 |

All four delimiter entries reset to the simulation value
`0xa37670c900000000`, length four. Profile zero resets with FEC disabled and
profiles one through three with FEC enabled. Configuration should be changed
while the relevant DMA direction is idle; the multi-bit values are static
across the user-clock boundaries during operation.

## Vivado block-design connection

1. Package `olt/rtl` as an RTL module or IP and add the GT Wizard example-design
   sources to the same project.
2. Connect `s_axil_*` to an MPSoC HPM master through AXI SmartConnect.
3. Connect `m_axi_*` to an MPSoC HP/HPC slave through AXI SmartConnect with a
   128-bit data path.
4. Connect `irq` to a PL-to-PS interrupt input.
5. Constrain the differential reference clock and GTH serial pins for the
   selected SFP cage. Use the GT Wizard-generated XDC as the starting point.
6. Apply CDC and timing constraints supplied by the GT Wizard and XPM macros.

## Current implementation boundary

This core provides the synthesizable transport and physical framing boundary.
The PS-memory downstream buffer is still expected to contain the complete FS
frame, including the BWmap and PLOAM content produced by software or another
RTL block. Profile-zero delimiter selection is used for the direct receive-arm
path. The simulation's DBA, PLOAM security, RS encoder/decoder, and dynamic
per-grant profile scheduler are not duplicated inside this first hardware core;
they can be inserted between the DMA width converters and the framer/aligner
without changing the MPSoC or GTH interfaces.

## Standalone regression

The self-checking Xcelium testbench is in `olt/tb/tb_xgspon_olt_top.sv` and the
simulation launcher is `olt/sim/run_xcelium.sh`. The behavioral models replace
only generated Xilinx IP boundaries; the OLT register, DMA, CDC wrapper,
gearbox, framing, alignment, and scrambling RTL are compiled unchanged.

The regression verifies reset register values, AXI4-Lite transactions, sticky
interrupts, 128-bit AXI memory reads and writes, downstream PSBd ordering,
downstream scrambling, BCDR receive arming, delimiter lock, upstream
descrambling, and exact PS-memory payload recovery.
