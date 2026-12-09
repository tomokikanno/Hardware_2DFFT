`timescale 1ns/1ps
// =============================================================================
// File       : fft2d_pkg.sv
// Description: Shared package for Board-Independent 2D-FFT + HBM2e Tile-Transpose
//              Subsystem (VHK158 xcvh1582 & Alveo V80 xcv80, 400 MHz target)
// =============================================================================
package fft2d_pkg;

  // ---------------------------------------------------------------------------
  // Default Transform & Tile Geometry
  // ---------------------------------------------------------------------------
  parameter int unsigned FFT2D_N_DEFAULT    = 1024;
  parameter int unsigned FFT2D_TILE_DEFAULT = 32;

  // ---------------------------------------------------------------------------
  // Data Sample & AXI4 HBM Port Constants
  // ---------------------------------------------------------------------------
  // 1 complex sample = 32 bits: {im[15:0], re[15:0]} (matches AMD xfft_v9_1)
  parameter int unsigned SAMPLE_W         = 32;
  parameter int unsigned COMP_W           = 16;
  parameter int unsigned WORD64_W         = 64;
  parameter int unsigned URAM_WORD_W      = 72;
  parameter int unsigned BRAM18_WORD_W    = 36;

  // 1 AXI4 beat = 256 bits = 8 samples = 32 bytes
  parameter int unsigned AXI_HBM_ADDR_W   = 64;
  parameter int unsigned AXI_HBM_DATA_W   = 256;
  parameter int unsigned AXI_HBM_STRB_W   = AXI_HBM_DATA_W / 8; // 32
  parameter int unsigned AXI_HBM_ID_W     = 4;
  parameter int unsigned SAMPLES_PER_BEAT = AXI_HBM_DATA_W / SAMPLE_W; // 8

  // AXI4 Burst encoding for 32-byte beats, INCR burst
  parameter logic [2:0]  AXI_SIZE_32B     = 3'b101;
  parameter logic [1:0]  AXI_BURST_INCR   = 2'b01;
  parameter logic [1:0]  AXI_RESP_OKAY    = 2'b00;

  // AXI4-Lite Control CSR Constants
  parameter int unsigned AXIL_ADDR_W      = 8;
  parameter int unsigned AXIL_DATA_W      = 32;

  // Default Fixed-Point Scaling Schedule (5 Radix-4 stages for N=1024):
  // {S4,S3,S2,S1,S0} = [2,2,2,1,1] from Stage 0 => /256 per 1D pass.
  // Recommended in model/MODEL_REPORT.md for diffraction holography:
  // 0 overflows, complex PSNR 68.42 dB on the synthetic RGBD Fresnel field.
  // (The former default 0x155 = [1,1,1,1,1] overflows 93,481 times on it.)
  parameter logic [9:0]  DEFAULT_SCALE_SCH = 10'b01_01_10_10_10; // 10'h16A

  // ---------------------------------------------------------------------------
  // Complex Sample Type ({im[15:0], re[15:0]})
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic signed [COMP_W-1:0] im;
    logic signed [COMP_W-1:0] re;
  } cplx16_t;

  // ---------------------------------------------------------------------------
  // CSR Register Offsets (Byte Addresses)
  // ---------------------------------------------------------------------------
  parameter logic [AXIL_ADDR_W-1:0] CSR_CTRL                 = 8'h00;
  parameter logic [AXIL_ADDR_W-1:0] CSR_STATUS               = 8'h04;
  parameter logic [AXIL_ADDR_W-1:0] CSR_NUM_FRAMES           = 8'h08;
  parameter logic [AXIL_ADDR_W-1:0] CSR_PLANE_A_LO           = 8'h10;
  parameter logic [AXIL_ADDR_W-1:0] CSR_PLANE_A_HI           = 8'h14;
  parameter logic [AXIL_ADDR_W-1:0] CSR_PLANE_B_LO           = 8'h18;
  parameter logic [AXIL_ADDR_W-1:0] CSR_PLANE_B_HI           = 8'h1C;
  parameter logic [AXIL_ADDR_W-1:0] CSR_LANE_STRIDE          = 8'h20;
  parameter logic [AXIL_ADDR_W-1:0] CSR_OUT_FRAMES_DONE      = 8'h24;
  parameter logic [AXIL_ADDR_W-1:0] CSR_TOTAL_CYCLES         = 8'h28;
  parameter logic [AXIL_ADDR_W-1:0] CSR_WR_FRAMES_DONE       = 8'h2C;
  parameter logic [AXIL_ADDR_W-1:0] CSR_RD_FRAMES_DONE       = 8'h30;
  parameter logic [AXIL_ADDR_W-1:0] CSR_WR_FIFO_MAX_LEVEL    = 8'h34;
  parameter logic [AXIL_ADDR_W-1:0] CSR_RD_FIFO_MIN_LEVEL    = 8'h38;
  parameter logic [AXIL_ADDR_W-1:0] CSR_AXI_WR_STALL_CYCLES  = 8'h3C;
  parameter logic [AXIL_ADDR_W-1:0] CSR_AXI_RD_STALL_CYCLES  = 8'h40;
  parameter logic [AXIL_ADDR_W-1:0] CSR_STEADY_FRAME_CYCLES  = 8'h44;

endpackage : fft2d_pkg
