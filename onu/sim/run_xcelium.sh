#!/usr/bin/env bash
set -eo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$script_dir"
source /home/harry/xc2307.env
set -u
xrun -64bit -clean -sv -timescale 1ns/1ps -access +rwc \
  -top tb_xgspon_onu_top -f onu_sim.f ../sw/xgspon_onu_dpi.c -l xrun.log
