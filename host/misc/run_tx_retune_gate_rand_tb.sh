#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
build_dir="${BLADERF_TEST_BUILD_DIR:-${repo_root}/host/build/tx_retune_gate_rand_tb}"
mkdir -p "${build_dir}"
cd "${build_dir}"

ghdl -a --std=08 \
    "${repo_root}/hdl/fpga/ip/nuand/synthesis/fifo_readwrite_p.vhd" \
    "${repo_root}/hdl/fpga/ip/nuand/synthesis/tx_retune_gate.vhd" \
    "${repo_root}/hdl/fpga/ip/nuand/simulation/tx_retune_gate_rand_tb.vhd"

ghdl -e --std=08 tx_retune_gate_rand_tb

ghdl -r --std=08 tx_retune_gate_rand_tb -gSEED=1 -gSTART_MODE=0 \
    --assert-level=error
ghdl -r --std=08 tx_retune_gate_rand_tb -gSEED=2 -gSTART_MODE=1 \
    --assert-level=error
ghdl -r --std=08 tx_retune_gate_rand_tb -gSEED=3 -gSTART_MODE=2 \
    --assert-level=error

echo "run_tx_retune_gate_rand_tb: PASS"
