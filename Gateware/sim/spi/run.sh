#!/usr/bin/env bash
# SPI link testbench (16 MHz mode 1, 16 channels) at several inter-byte gaps (SCK periods).
set -euo pipefail
cd "$(dirname "$0")"
command -v verilator >/dev/null || source "$HOME/tools/oss-cad-suite/environment"
for gap in ${@:-8 6 4 2}; do
    rm -rf obj_dir
    verilator --binary --timing -j 8 -Wno-fatal -Wno-lint -Wno-style -Wno-WIDTHTRUNC -Wno-WIDTHEXPAND \
        +define+GAP=$gap --top-module tb_spi tb_spi.sv ../../mcu_spi.sv ../../regs.sv > verilator.log 2>&1 \
        || { tail -20 verilator.log; exit 1; }
    ./obj_dir/Vtb_spi | grep -E "PASS|FAIL|want|wrong"
    echo
done
