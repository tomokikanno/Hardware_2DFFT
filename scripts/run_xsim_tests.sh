#!/usr/bin/env bash
# =============================================================================
# File       : run_xsim_tests.sh
# Description: End-to-end Vivado 2025.2 xsim regression suite for Phase 3
#              1024x1024 2D-FFT + HBM2e Tile-Transpose RTL Subsystem:
#                0. DPI-C AMD xfft_v9_1 Bit-Accurate C-Model vs VHDL xfft_v9_1_15
#                1. Test 1: 3x 1024x1024 Transpose + XOR Swizzle + 2000-clk Stall
#                2. Test 2a: Full Subsystem NUM_LANES=1 (2x 1024x1024 vs numpy.fft.fft2)
#                3. Test 2b: Full Subsystem NUM_LANES=3 RGB (2x 1024x1024 vs numpy.fft.fft2)
# =============================================================================
set -euo pipefail

# リポジトリのルート（このスクリプトの1つ上）と Vivado のインストール先。
# XILINX_ROOT は環境変数で上書き可能（例: XILINX_ROOT=/opt/Xilinx/2025.2）。
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="${ROOT_DIR}/build/ooc_fft2d"
XILINX_ROOT="${XILINX_ROOT:-/tools/Xilinx/2025.2}"
VIVADO_BIN="${XILINX_ROOT}/Vivado/bin"
CMODEL_ZIP="${XILINX_ROOT}/data/ip/xilinx/xfft_v9_1/cmodel/xfft_v9_1_bitacc_cmodel_lin64.zip"

mkdir -p "${BUILD_DIR}/cmodel"
unzip -oq "${CMODEL_ZIP}" -d "${BUILD_DIR}/cmodel"

RTL_SRCS=(
  "${ROOT_DIR}/rtl/pkg/fft2d_pkg.sv"
  "${ROOT_DIR}/rtl/transpose/uram_strip_buf.sv"
  "${ROOT_DIR}/rtl/transpose/tile_transpose_fifo.sv"
  "${ROOT_DIR}/rtl/transpose/tile_prefetch_fifo.sv"
  "${ROOT_DIR}/rtl/dma/axi_tile_wr_master.sv"
  "${ROOT_DIR}/rtl/dma/axi_tile_rd_master.sv"
  "${ROOT_DIR}/rtl/dma/frame_pingpong_ctrl.sv"
  "${ROOT_DIR}/rtl/dma/axi_tile_arbiter.sv"
  "${ROOT_DIR}/rtl/core/fft2d_csr.sv"
  "${ROOT_DIR}/rtl/core/fft2d_lane.sv"
  "${ROOT_DIR}/rtl/top/fft2d_hbm_subsystem.sv"
)

echo "=== [1/4] Test 1: 3-Frame 1024x1024 Transpose Bit-Exactness + 2000-clk HBM Stall ==="
mkdir -p "${BUILD_DIR}/sim_test1"
pushd "${BUILD_DIR}/sim_test1" > /dev/null
"${VIVADO_BIN}/xvlog" -nolog "${XILINX_ROOT}/Vivado/data/verilog/src/glbl.v"
"${VIVADO_BIN}/xvlog" -sv -nolog "${RTL_SRCS[@]}" \
  "${ROOT_DIR}/tb/core/axi_hbm_behav_model.sv" \
  "${ROOT_DIR}/tb/core/tb_transpose_1024.sv"
"${VIVADO_BIN}/xelab" -nolog -O3 -mt 4 -debug off -L xpm -L unisims_ver -L secureip \
  work.tb_transpose_1024 work.glbl -s sim_transpose_1024
"${VIVADO_BIN}/xsim" sim_transpose_1024 -log test1_transpose.log -R
popd > /dev/null

echo "=== [2/4] Build DPI-C Bridge for AMD Official xfft_v9_1 Bit-Accurate C-Model ==="
mkdir -p "${BUILD_DIR}/sim_dpic_check"
pushd "${BUILD_DIR}/sim_dpic_check" > /dev/null
"${VIVADO_BIN}/xsc" -mt 4 "${ROOT_DIR}/tb/core/xfft_v9_1_dpic.c" \
  --gcc_compile_options "-I${BUILD_DIR}/cmodel" \
  --gcc_link_options "-L${BUILD_DIR}/cmodel -Wl,-rpath,${BUILD_DIR}/cmodel -lIp_xfft_v9_1_bitacc_cmodel -lIp_floating_point_v7_1_bitacc_cmodel -l:libgmp.so.11 -l:libmpfr.so.4 -lm" \
  -o libxfft_dpic
popd > /dev/null

export LD_LIBRARY_PATH="${BUILD_DIR}/cmodel:${LD_LIBRARY_PATH:-}"

for LANES in 1 3; do
  echo "=== [Test 2] Full 1024x1024 2D-FFT + HBM2e Subsystem (NUM_LANES=${LANES}, 2 Frames) ==="
  SIM_DIR="${BUILD_DIR}/sim_test2_${LANES}lane"
  mkdir -p "${SIM_DIR}"
  cp -f "${BUILD_DIR}/sim_dpic_check/libxfft_dpic.so" "${SIM_DIR}/"
  python3 "${ROOT_DIR}/scripts/verify_fft2d_xsim.py" gen --dir "${SIM_DIR}/vecs" --num-lanes "${LANES}" --num-frames 2
  pushd "${SIM_DIR}" > /dev/null
  "${VIVADO_BIN}/xvlog" -nolog "${XILINX_ROOT}/Vivado/data/verilog/src/glbl.v"
  "${VIVADO_BIN}/xvlog" -sv -nolog "${ROOT_DIR}/tb/core/xfft_1024_fixed_dpic.sv" \
    "${RTL_SRCS[@]}" \
    "${ROOT_DIR}/tb/core/axi_hbm_behav_model.sv" \
    "${ROOT_DIR}/tb/core/tb_fft2d_hbm_subsystem.sv"
  "${VIVADO_BIN}/xelab" -nolog -O3 -mt 4 -debug off \
    -sv_root "${SIM_DIR}" -sv_lib libxfft_dpic \
    -generic_top "NUM_LANES=${LANES}" -generic_top "NUM_FRAMES=2" \
    -L xpm -L unisims_ver -L secureip work.tb_fft2d_hbm_subsystem work.glbl -s "sim_fft2d_${LANES}lane"
  "${VIVADO_BIN}/xsim" "sim_fft2d_${LANES}lane" -log "test2_${LANES}lane.log" \
    -testplusarg "VEC_DIR=${SIM_DIR}/vecs" -R
  popd > /dev/null
  python3 "${ROOT_DIR}/scripts/verify_fft2d_xsim.py" check --dir "${SIM_DIR}/vecs" --num-lanes "${LANES}" --num-frames 2
done

echo "=== ALL XSIM VERIFICATION TESTS PASSED ==="
