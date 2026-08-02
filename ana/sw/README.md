# Analyzer PetaLinux userspace capture utility

`xgspon-ana` configures the analyzer's AXI-Lite bank, arms the DS and/or US
write-DMA engines with a reserved PS-memory window, waits for capture
completion, and dumps the captured binary records to a file. It never writes
to the core's DMA path (the analyzer has no AXI4 read channel; there is
nothing to send).

Build natively on the KR260 with `make CC=gcc`, or with the PetaLinux SDK:

```sh
source /opt/petalinux_sdk/environment-setup-cortexa72-cortexa53-xilinx-linux
make
```

Examples:

```sh
sudo ./xgspon-ana --init
sudo ./xgspon-ana --status
sudo ./xgspon-ana --ds-out ds_capture.bin --ds-length 4320   # 10 DS records
sudo ./xgspon-ana --us-out us_capture.bin --us-length 2880   # 10 US records
sudo ./xgspon-ana --regs-base 0xa0000000 --dma-base 0x70000000 --status
```

Record layouts (fixed-size, documented in
`ana/doc/XGSPON_ANALYZER_FPGA_CORE.md` and in the header comments of
`ana/rtl/xgspon_ana_ds_capture.sv` / `ana/rtl/xgspon_ana_us_capture.sv`):

- DS record: 432 bytes (108 x 32-bit words) -- HLend/BWmap/PLOAM/XGEM header
  fields, HEC status, recovered SFC/OC, and the captured XGEM payload.
- US record: 288 bytes (72 x 32-bit words) -- the BWmap allocation that
  produced the grant, and the RS-decoder-output payload.

Reserve at least 2 MiB at the DMA address and exclude it from Linux, exactly
as documented in `olt/sw/README.md`. `/dev/mem` must be enabled.

## DPI simulation mode

`xgspon_ana_dpi.c` compiles this same source with `XGSPON_DPI` enabled. The
standalone RTL testbench (`ana/tb/tb_xgspon_ana_top.sv`) exports AXI-Lite and
record-checking tasks to C, so the C-side configuration/arm/wait sequence
acts as the PS software role, matching `olt/sw`/`onu/sw`'s own DPI mode.
`ana/sim/run_xcelium.sh` builds and loads the DPI code automatically.
