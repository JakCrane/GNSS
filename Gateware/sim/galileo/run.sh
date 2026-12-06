#!/usr/bin/env bash
# Channel testbench, GPS, Galileo and BeiDou B1C modes, on synthetic signals (gen.py):
# correlation peak / early-late balance / dump period in both modes, Galileo data-symbol
# signs, wrong-code and wrong-mode rejection. Prints PASS or FAIL. Uses Verilator
# (iverilog works too, but takes ~15 min).
set -euo pipefail
cd "$(dirname "$0")"
command -v verilator >/dev/null || source "$HOME/tools/oss-cad-suite/environment"
G=../..
python3 gen.py
E=$(python3 -c "import json; e=json.load(open('info.json'))['bds_expect']; print(' '.join('+define+BEXP%d=%d' % (i, v) for i, v in enumerate(e)))")
rm -rf obj_dir
verilator --binary --timing -j 8 $E -Wno-fatal -Wno-lint -Wno-style -Wno-WIDTHTRUNC -Wno-WIDTHEXPAND \
    --top-module tb_ch tb_ch.sv $G/channel.sv $G/ca_gen.sv $G/nco.sv $G/mixer.sv > verilator.log
./obj_dir/Vtb_ch
