# OLT standalone Xcelium simulation

Run:

```bash
cd /data/xgspon/olt/sim
./run_xcelium.sh
```

The regression uses behavioral replacements for the generated Xilinx GTH and
XPM CDC/FIFO macros. It checks AXI4-Lite reset defaults, interrupt handling,
128-bit memory reads and writes, downstream PSBd and scrambling, and upstream
delimiter alignment and descrambling. Vivado implementation must use the real
GT Wizard and XPM sources described in `../doc/XGSPON_OLT_FPGA_CORE.md`.
