`timescale 1ns/1ps
// =============================================================================
// File       : fft2d_csr.sv
// Description: AXI4-Lite (32-bit) Control & Hardware Telemetry Register Block
//              for fft2d_hbm_subsystem.
// =============================================================================
module fft2d_csr
  import fft2d_pkg::*;
#(
  parameter int unsigned N         = FFT2D_N_DEFAULT,
  parameter int unsigned NUM_LANES = 1
) (
  input  logic                      aclk,
  input  logic                      aresetn,

  // AXI4-Lite Slave Interface (32-bit)
  input  logic [AXIL_ADDR_W-1:0]    s_axi_awaddr,
  input  logic                      s_axi_awvalid,
  output logic                      s_axi_awready,
  input  logic [AXIL_DATA_W-1:0]    s_axi_wdata,
  input  logic [AXIL_DATA_W/8-1:0]  s_axi_wstrb,
  input  logic                      s_axi_wvalid,
  output logic                      s_axi_wready,
  output logic [1:0]                s_axi_bresp,
  output logic                      s_axi_bvalid,
  input  logic                      s_axi_bready,
  input  logic [AXIL_ADDR_W-1:0]    s_axi_araddr,
  input  logic                      s_axi_arvalid,
  output logic                      s_axi_arready,
  output logic [AXIL_DATA_W-1:0]    s_axi_rdata,
  output logic [1:0]                s_axi_rresp,
  output logic                      s_axi_rvalid,
  input  logic                      s_axi_rready,

  // Control Outputs
  output logic                      start_pulse_o,
  output logic                      soft_rst_pulse_o,
  output logic                      xor_swizzle_en_o,
  output logic                      inv_fft_o,
  output logic [9:0]                row_fft_scale_sch_o,
  output logic [9:0]                col_fft_scale_sch_o,
  output logic [31:0]               num_frames_o,
  output logic [AXI_HBM_ADDR_W-1:0] plane_a_base_o,
  output logic [AXI_HBM_ADDR_W-1:0] plane_b_base_o,
  output logic [31:0]               lane_stride_o,

  // Status & Telemetry Inputs
  input  logic                      busy_i,
  input  logic                      done_i,
  input  logic [31:0]               out_frames_done_i,
  input  logic [31:0]               total_cycles_i,
  input  logic [31:0]               wr_frames_done_i,
  input  logic [31:0]               rd_frames_done_i,
  input  logic [31:0]               wr_fifo_max_level_i,
  input  logic [31:0]               rd_fifo_min_level_i,
  input  logic [31:0]               axi_wr_stall_cycles_i,
  input  logic [31:0]               axi_rd_stall_cycles_i,
  input  logic [31:0]               steady_frame_cycles_i
);

  // ---------------------------------------------------------------------------
  // Configuration Registers
  // ---------------------------------------------------------------------------
  logic        xor_swizzle_en_q;
  logic        inv_fft_q;
  logic [9:0]  fft_scale_sch_q;
  logic        col_scale_sep_en_q;
  logic [9:0]  col_fft_scale_sch_q;
  logic [31:0] num_frames_q;
  logic [31:0] plane_a_lo_q, plane_a_hi_q;
  logic [31:0] plane_b_lo_q, plane_b_hi_q;
  logic [31:0] lane_stride_q;

  assign xor_swizzle_en_o    = xor_swizzle_en_q;
  assign inv_fft_o           = inv_fft_q;
  assign row_fft_scale_sch_o = fft_scale_sch_q;
  assign col_fft_scale_sch_o = col_scale_sep_en_q ? col_fft_scale_sch_q : fft_scale_sch_q;
  assign num_frames_o        = num_frames_q;
  assign plane_a_base_o      = {plane_a_hi_q, plane_a_lo_q};
  assign plane_b_base_o      = {plane_b_hi_q, plane_b_lo_q};
  assign lane_stride_o       = lane_stride_q;

  // ---------------------------------------------------------------------------
  // AXI4-Lite Write FSM (accepts AW & W independently or simultaneously)
  // ---------------------------------------------------------------------------
  logic                   aw_captured_q, w_captured_q;
  logic [AXIL_ADDR_W-1:0] awaddr_q;
  logic [AXIL_DATA_W-1:0] wdata_q;
  logic [3:0]             wstrb_q;

  assign s_axi_awready = (~aw_captured_q) && (~s_axi_bvalid);
  assign s_axi_wready  = (~w_captured_q)  && (~s_axi_bvalid);
  assign s_axi_bresp   = AXI_RESP_OKAY;

  logic wr_fire;
  logic [AXIL_ADDR_W-1:0] eff_awaddr;
  logic [AXIL_DATA_W-1:0] eff_wdata;
  logic [3:0]             eff_wstrb;

  assign wr_fire    = (aw_captured_q || (s_axi_awvalid && s_axi_awready))
                   && (w_captured_q  || (s_axi_wvalid  && s_axi_wready))
                   && (~s_axi_bvalid);
  assign eff_awaddr = aw_captured_q ? awaddr_q : s_axi_awaddr;
  assign eff_wdata  = w_captured_q  ? wdata_q  : s_axi_wdata;
  assign eff_wstrb  = w_captured_q  ? wstrb_q  : s_axi_wstrb;

  function automatic logic [31:0] apply_wstrb(
    input logic [31:0] old_val,
    input logic [31:0] new_val,
    input logic [3:0]  strb
  );
    logic [31:0] res;
    for (int b = 0; b < 4; b++) begin
      res[b*8 +: 8] = strb[b] ? new_val[b*8 +: 8] : old_val[b*8 +: 8];
    end
    return res;
  endfunction

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      aw_captured_q       <= 1'b0;
      w_captured_q        <= 1'b0;
      awaddr_q            <= '0;
      wdata_q             <= '0;
      wstrb_q             <= '0;
      s_axi_bvalid        <= 1'b0;
      start_pulse_o       <= 1'b0;
      soft_rst_pulse_o    <= 1'b0;
      xor_swizzle_en_q    <= 1'b1;
      inv_fft_q           <= 1'b0;
      fft_scale_sch_q     <= DEFAULT_SCALE_SCH;
      col_scale_sep_en_q  <= 1'b0;
      col_fft_scale_sch_q <= DEFAULT_SCALE_SCH;
      num_frames_q        <= 32'd1;
      plane_a_lo_q        <= 32'h0000_0000;
      plane_a_hi_q        <= 32'h0000_0000;
      plane_b_lo_q        <= 32'h0040_0000;
      plane_b_hi_q        <= 32'h0000_0000;
      lane_stride_q       <= 32'h0080_0000;
    end else begin
      start_pulse_o    <= 1'b0;
      soft_rst_pulse_o <= 1'b0;

      if (s_axi_awvalid && s_axi_awready) begin
        awaddr_q      <= s_axi_awaddr;
        aw_captured_q <= 1'b1;
      end
      if (s_axi_wvalid && s_axi_wready) begin
        wdata_q      <= s_axi_wdata;
        wstrb_q      <= s_axi_wstrb;
        w_captured_q <= 1'b1;
      end

      if (wr_fire) begin
        aw_captured_q <= 1'b0;
        w_captured_q  <= 1'b0;
        s_axi_bvalid  <= 1'b1;

        case ({eff_awaddr[AXIL_ADDR_W-1:2], 2'b00})
          CSR_CTRL: begin
            if (eff_wstrb[0]) begin
              start_pulse_o    <= eff_wdata[0];
              xor_swizzle_en_q <= eff_wdata[1];
              inv_fft_q        <= eff_wdata[2];
              soft_rst_pulse_o <= eff_wdata[3];
            end
            begin
              logic [31:0] merged;
              merged = apply_wstrb(
                {7'b0, col_fft_scale_sch_q, col_scale_sep_en_q, fft_scale_sch_q, 1'b0, inv_fft_q, xor_swizzle_en_q, 1'b0},
                eff_wdata,
                eff_wstrb
              );
              fft_scale_sch_q     <= merged[13:4];
              col_scale_sep_en_q  <= merged[14];
              col_fft_scale_sch_q <= merged[24:15];
            end
          end
          CSR_NUM_FRAMES:  num_frames_q  <= apply_wstrb(num_frames_q,  eff_wdata, eff_wstrb);
          CSR_PLANE_A_LO:  plane_a_lo_q  <= apply_wstrb(plane_a_lo_q,  eff_wdata, eff_wstrb);
          CSR_PLANE_A_HI:  plane_a_hi_q  <= apply_wstrb(plane_a_hi_q,  eff_wdata, eff_wstrb);
          CSR_PLANE_B_LO:  plane_b_lo_q  <= apply_wstrb(plane_b_lo_q,  eff_wdata, eff_wstrb);
          CSR_PLANE_B_HI:  plane_b_hi_q  <= apply_wstrb(plane_b_hi_q,  eff_wdata, eff_wstrb);
          CSR_LANE_STRIDE: lane_stride_q <= apply_wstrb(lane_stride_q, eff_wdata, eff_wstrb);
          default: ;
        endcase
      end else if (s_axi_bvalid && s_axi_bready) begin
        s_axi_bvalid <= 1'b0;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // AXI4-Lite Read FSM
  // ---------------------------------------------------------------------------
  assign s_axi_arready = ~s_axi_rvalid;
  assign s_axi_rresp   = AXI_RESP_OKAY;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      s_axi_rvalid <= 1'b0;
      s_axi_rdata  <= '0;
    end else begin
      if (s_axi_arvalid && s_axi_arready) begin
        s_axi_rvalid <= 1'b1;
        case ({s_axi_araddr[AXIL_ADDR_W-1:2], 2'b00})
          CSR_CTRL:                s_axi_rdata <= {7'b0, col_fft_scale_sch_q, col_scale_sep_en_q, fft_scale_sch_q, 1'b0, inv_fft_q, xor_swizzle_en_q, 1'b0};
          CSR_STATUS:              s_axi_rdata <= {16'(N), 8'(NUM_LANES), 6'b0, done_i, busy_i};
          CSR_NUM_FRAMES:          s_axi_rdata <= num_frames_q;
          CSR_PLANE_A_LO:          s_axi_rdata <= plane_a_lo_q;
          CSR_PLANE_A_HI:          s_axi_rdata <= plane_a_hi_q;
          CSR_PLANE_B_LO:          s_axi_rdata <= plane_b_lo_q;
          CSR_PLANE_B_HI:          s_axi_rdata <= plane_b_hi_q;
          CSR_LANE_STRIDE:         s_axi_rdata <= lane_stride_q;
          CSR_OUT_FRAMES_DONE:     s_axi_rdata <= out_frames_done_i;
          CSR_TOTAL_CYCLES:        s_axi_rdata <= total_cycles_i;
          CSR_WR_FRAMES_DONE:      s_axi_rdata <= wr_frames_done_i;
          CSR_RD_FRAMES_DONE:      s_axi_rdata <= rd_frames_done_i;
          CSR_WR_FIFO_MAX_LEVEL:   s_axi_rdata <= wr_fifo_max_level_i;
          CSR_RD_FIFO_MIN_LEVEL:   s_axi_rdata <= rd_fifo_min_level_i;
          CSR_AXI_WR_STALL_CYCLES: s_axi_rdata <= axi_wr_stall_cycles_i;
          CSR_AXI_RD_STALL_CYCLES: s_axi_rdata <= axi_rd_stall_cycles_i;
          CSR_STEADY_FRAME_CYCLES: s_axi_rdata <= steady_frame_cycles_i;
          default:                 s_axi_rdata <= 32'h0000_0000;
        endcase
      end else if (s_axi_rvalid && s_axi_rready) begin
        s_axi_rvalid <= 1'b0;
      end
    end
  end

endmodule : fft2d_csr
