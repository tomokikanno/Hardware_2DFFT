// =============================================================================
// File       : xfft_v9_1_dpic.c
// Description: SystemVerilog DPI-C bridge to AMD Official Bit-Accurate C Model
//              (libIp_xfft_v9_1_bitacc_cmodel.so) for xfft_v9_1 (N=1024, 16-bit
//              fixed-point, Pipelined Streaming I/O, Scaled, Convergent Rounding).
// =============================================================================
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "svdpi.h"
#include "xfft_v9_1_bitacc_cmodel.h"

static struct xilinx_ip_xfft_v9_1_state* g_xfft_state = NULL;

static void ensure_state_init(void) {
  if (g_xfft_state == NULL) {
    struct xilinx_ip_xfft_v9_1_generics generics;
    generics.C_NFFT_MAX        = 10; // 1024
    generics.C_ARCH            = 3;  // pipelined_streaming_io
    generics.C_HAS_NFFT        = 0;
    generics.C_USE_FLT_PT      = 0;  // fixed_point
    generics.C_INPUT_WIDTH     = 16;
    generics.C_TWIDDLE_WIDTH   = 16;
    generics.C_HAS_SCALING     = 1;  // scaled
    generics.C_HAS_BFP         = 0;
    generics.C_HAS_ROUNDING    = 1;  // convergent_rounding
    generics.C_NSSR            = 1;
    generics.C_SYSTOLICFFT_INV = 0;
    g_xfft_state = xilinx_ip_xfft_v9_1_create_state(generics);
    if (g_xfft_state == NULL) {
      fprintf(stderr, "[XFFT_DPIC] FATAL: xilinx_ip_xfft_v9_1_create_state failed!\n");
      exit(1);
    }
  }
}

void xfft1024_bitacc_run_dpi(
    int             cfg_tdata,
    const uint32_t* in_ptr,
    uint32_t*       out_ptr
) {
  ensure_state_init();

  double xn_re[1024];
  double xn_im[1024];
  double xk_re[1024];
  double xk_im[1024];
  int    scaling_sch[5];

  for (int i = 0; i < 1024; i++) {
    uint32_t w  = in_ptr[i];
    int16_t  re = (int16_t)(w & 0xFFFFu);
    int16_t  im = (int16_t)((w >> 16) & 0xFFFFu);
    xn_re[i] = ((double)re) / 32768.0;
    xn_im[i] = ((double)im) / 32768.0;
  }

  for (int s = 0; s < 5; s++) {
    scaling_sch[s] = (cfg_tdata >> (1 + 2 * s)) & 0x3;
  }

  struct xilinx_ip_xfft_v9_1_inputs inputs;
  inputs.nfft             = 10;
  inputs.xn_re            = xn_re;
  inputs.xn_re_size       = 1024;
  inputs.xn_im            = xn_im;
  inputs.xn_im_size       = 1024;
  inputs.scaling_sch      = scaling_sch;
  inputs.scaling_sch_size = 5;
  inputs.direction        = cfg_tdata & 0x1;

  struct xilinx_ip_xfft_v9_1_outputs outputs;
  outputs.xk_re      = xk_re;
  outputs.xk_re_size = 1024;
  outputs.xk_im      = xk_im;
  outputs.xk_im_size = 1024;
  outputs.blk_exp    = 0;
  outputs.overflow   = 0;

  if (xilinx_ip_xfft_v9_1_bitacc_simulate(g_xfft_state, inputs, &outputs) != 0) {
    fprintf(stderr, "[XFFT_DPIC] ERROR: xilinx_ip_xfft_v9_1_bitacc_simulate failed!\n");
    exit(1);
  }

  for (int i = 0; i < 1024; i++) {
    int32_t  re_i = (int32_t)llround(xk_re[i] * 32768.0);
    int32_t  im_i = (int32_t)llround(xk_im[i] * 32768.0);
    uint16_t re_u = (uint16_t)(re_i & 0xFFFF);
    uint16_t im_u = (uint16_t)(im_i & 0xFFFF);
    out_ptr[i]    = (((uint32_t)im_u) << 16) | ((uint32_t)re_u);
  }
}
