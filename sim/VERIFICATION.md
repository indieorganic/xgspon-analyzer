# Optional assertions and functional coverage

The normal regression remains unchanged. The optional verification layer is
enabled through `run_verification.sh`:

```sh
cd /data/xgspon/xcelium
./run_verification.sh --assertions
./run_verification.sh --coverage
./run_verification.sh --all
```

Assertions check AXI-Stream payload stability under backpressure, legal ONU
activation-state transitions, non-overlapping DBA grants, the two-cycle
BWmap-schedule-to-SOP relationship, unsolicited SOP pulses, and downstream
frame length.

Functional coverage records all seven activation states and their legal
transitions, burst profiles 0-3, provisioned/broadcast/default/other Port-IDs,
accepted/rejected/malformed paths, correctable and uncorrectable HEC paths,
SOP timing, complete frames, and activation/profile crosses. Xcelium writes its
coverage database when `--coverage` or `--all` is selected and the monitor also
prints its covergroup percentage at simulation exit.

The generated launcher accepts these environment hooks for automation:

- `XGSPON_XMVLOG_OPTS`
- `XGSPON_XMELAB_OPTS`
- `XGSPON_XMSIM_OPTS`
