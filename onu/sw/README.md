# ONU PetaLinux userspace replay utility

`xgspon-onu` controls the ONU AXI-Lite bank and exposes the upstream/downstream
DMA buffers through reserved PS memory. The default AXI-Lite address is
`0x80000000`; the default DMA memory address is `0x60000000`.

Build natively with `make CC=gcc`, or source the PetaLinux A53 SDK environment
and run `make`.

Simulation `.hex` input is accepted with `--hex-line`; each MSB-first 32-bit
word is converted to the little-endian layout expected in PS memory.

```sh
sudo ./xgspon-onu --init
sudo ./xgspon-onu --status
sudo ./xgspon-onu --rx-out ds_payload.bin --rx-length 135432
sudo ./xgspon-onu --tx us_payload.bin --tx-length 520
sudo ./xgspon-onu --tx us_payload.bin --rx-out ds_payload.bin
```

The receive operation is armed before the combined control write starts the
upstream DMA. For realistic three-board replay, start the ONU receive commands
before starting the OLT; upstream start remains a software pulse in the current
RTL and should be issued at the desired BWmap response time.

Reserve a 2 MiB `no-map` region at `0x60000000` in the PetaLinux device tree and
enable `/dev/mem`. The first 1 MiB is the TX slot and the second is the RX slot.
Use `--regs-base` and `--dma-base` when the Vivado address map changes. The PL
master is non-coherent, so do not use ordinary cached Linux RAM for this tool.
For production, replace `/dev/mem` with a UIO/dma-buf driver that owns the
reserved memory and performs explicit cache maintenance.

`xgspon_onu_dpi.c` compiles the same software source in DPI mode. The ONU
standalone testbench exports its AXI-Lite bus, PS-memory model, and timing hooks;
the C code performs the register configuration and DMA replay that was formerly
hard-coded in SystemVerilog. `onu/sim/run_xcelium.sh` enables it automatically.
