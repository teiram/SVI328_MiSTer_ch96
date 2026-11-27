#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p sim/vvp sim/vcd
iverilog -g2012 -o sim/vvp/tb_psram_sdram_svi.vvp \
  rtl/psram.sv rtl/psram_cal3.sv rtl/psram_dps.sv rtl/psram_sdram_svi.sv \
  rtl/svi_sdram_arb.sv sim/aps6404l_model.sv sim/tb_psram_sdram_svi.sv
vvp sim/vvp/tb_psram_sdram_svi.vvp
