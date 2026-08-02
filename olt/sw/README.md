# OLT PetaLinux userspace replay utility

`xgspon-olt` controls the OLT AXI-Lite bank and uses a reserved PS-memory
window for the PL AXI DMA master. Defaults are AXI-Lite `0x80000000` and DMA
memory `0x60000000`; both can be overridden without rebuilding.

Build natively on the KR260 with `make CC=gcc`, or with the PetaLinux SDK:

```sh
source /opt/petalinux_sdk/environment-setup-cortexa72-cortexa53-xilinx-linux
make
```

Examples:

```sh
sudo ./xgspon-olt --init
sudo ./xgspon-olt --status
sudo ./xgspon-olt --tx ds_payload.bin --rx-out us_payload.bin --rx-length 520
sudo ./xgspon-olt --tx ds_frame.hex --hex-line 1 --rx-out us_payload.bin
sudo ./xgspon-olt --regs-base 0xa0000000 --dma-base 0x70000000 --status
```

The `.hex` reader accepts the original testbench format: one complete frame as
a contiguous, MSB-first hexadecimal line. Its 32-bit words are converted to
little-endian PS-memory layout; binary input is copied unchanged.
The OLT adds PSBd and scrambling, so input begins with the downstream FS/XGEM
payload rather than serialized PSBd bytes.

Reserve at least 2 MiB at the DMA address and exclude it from Linux. For
example, add `reserved-memory` with `reg = <0x0 0x60000000 0x0 0x00200000>` and
`no-map` to the system device tree. `/dev/mem` must be enabled. The design uses
non-coherent AXI attributes; the reserved uncached mapping is required. A UIO
or dma-buf kernel driver is preferable for a production system.

## DPI simulation mode

`xgspon_olt_dpi.c` compiles this same source with `XGSPON_DPI` enabled. The
standalone RTL testbench exports AXI-Lite, PS-memory, and timing tasks to C, so
the C-side configuration and descriptor sequence acts as the ZynqMP PS model.
`olt/sim/run_xcelium.sh` builds and loads the DPI code automatically.
