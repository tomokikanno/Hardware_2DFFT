`timescale 1ns/1ps
// =============================================================================
// File       : fft2d_hbm_subsystem.sv
// Description: Board-Independent Multi-Lane 1024x1024 2D-FFT + HBM2e Tile-Transpose
//              Subsystem Top-Level (Target: VHK158 xcvh1582 & Alveo V80 xcv80 @ 400 MHz).
//              Exposes:
//                - s_axis_in  [NUM_LANES] (32-bit complex stream per lane)
//                - m_axis_out [NUM_LANES] (32-bit complex stream per lane)
//                - m_axi_hbm              (256-bit AXI4 @ 400 MHz to HBM_NMU)
//                - s_axi_ctrl             (32-bit AXI4-Lite CSR & Telemetry)
// =============================================================================
module fft2d_hbm_subsystem
  import fft2d_pkg::*;
#(
  parameter int unsigned NUM_LANES       = 1,
  parameter int unsigned N               = FFT2D_N_DEFAULT,
  parameter int unsigned TILE            = FFT2D_TILE_DEFAULT,
  parameter int unsigned MAX_OUTSTANDING = 8,
  parameter bit          BYPASS_FFT      = 1'b0
) (
  input  logic                                  aclk,
  input  logic                                  aresetn,

  // Multi-Lane AXI4-Stream Input (Row-Major 1024x1024 Complex Samples)
  input  logic [NUM_LANES-1:0][SAMPLE_W-1:0]    s_axis_in_tdata,
  input  logic [NUM_LANES-1:0]                  s_axis_in_tvalid,
  output logic [NUM_LANES-1:0]                  s_axis_in_tready,
  input  logic [NUM_LANES-1:0]                  s_axis_in_tlast,

  // Multi-Lane AXI4-Stream Output (Column-Major 1024x1024 2D-FFT Complex Samples)
  output logic [NUM_LANES-1:0][SAMPLE_W-1:0]    m_axis_out_tdata,
  output logic [NUM_LANES-1:0]                  m_axis_out_tvalid,
  input  logic [NUM_LANES-1:0]                  m_axis_out_tready,
  output logic [NUM_LANES-1:0]                  m_axis_out_tlast,

  // Shared 256-bit AXI4 Master Interface to HBM2e Pseudo-Channel (HBM_NMU @ 400 MHz)
  output logic [AXI_HBM_ID_W-1:0]               m_axi_hbm_awid,
  output logic [AXI_HBM_ADDR_W-1:0]             m_axi_hbm_awaddr,
  output logic [7:0]                            m_axi_hbm_awlen,
  output logic [2:0]                            m_axi_hbm_awsize,
  output logic [1:0]                            m_axi_hbm_awburst,
  output logic                                  m_axi_hbm_awvalid,
  input  logic                                  m_axi_hbm_awready,

  output logic [AXI_HBM_DATA_W-1:0]             m_axi_hbm_wdata,
  output logic [AXI_HBM_STRB_W-1:0]             m_axi_hbm_wstrb,
  output logic                                  m_axi_hbm_wlast,
  output logic                                  m_axi_hbm_wvalid,
  input  logic                                  m_axi_hbm_wready,

  input  logic [AXI_HBM_ID_W-1:0]               m_axi_hbm_bid,
  input  logic [1:0]                            m_axi_hbm_bresp,
  input  logic                                  m_axi_hbm_bvalid,
  output logic                                  m_axi_hbm_bready,

  output logic [AXI_HBM_ID_W-1:0]               m_axi_hbm_arid,
  output logic [AXI_HBM_ADDR_W-1:0]             m_axi_hbm_araddr,
  output logic [7:0]                            m_axi_hbm_arlen,
  output logic [2:0]                            m_axi_hbm_arsize,
  output logic [1:0]                            m_axi_hbm_arburst,
  output logic                                  m_axi_hbm_arvalid,
  input  logic                                  m_axi_hbm_arready,

  input  logic [AXI_HBM_ID_W-1:0]               m_axi_hbm_rid,
  input  logic [AXI_HBM_DATA_W-1:0]             m_axi_hbm_rdata,
  input  logic [1:0]                            m_axi_hbm_rresp,
  input  logic                                  m_axi_hbm_rlast,
  input  logic                                  m_axi_hbm_rvalid,
  output logic                                  m_axi_hbm_rready,

  // AXI4-Lite 32-bit Control & Telemetry Slave Interface
  input  logic [AXIL_ADDR_W-1:0]                s_axi_ctrl_awaddr,
  input  logic                                  s_axi_ctrl_awvalid,
  output logic                                  s_axi_ctrl_awready,
  input  logic [AXIL_DATA_W-1:0]                s_axi_ctrl_wdata,
  input  logic [AXIL_DATA_W/8-1:0]              s_axi_ctrl_wstrb,
  input  logic                                  s_axi_ctrl_wvalid,
  output logic                                  s_axi_ctrl_wready,
  output logic [1:0]                            s_axi_ctrl_bresp,
  output logic                                  s_axi_ctrl_bvalid,
  input  logic                                  s_axi_ctrl_bready,
  input  logic [AXIL_ADDR_W-1:0]                s_axi_ctrl_araddr,
  input  logic                                  s_axi_ctrl_arvalid,
  output logic                                  s_axi_ctrl_arready,
  output logic [AXIL_DATA_W-1:0]                s_axi_ctrl_rdata,
  output logic [1:0]                            s_axi_ctrl_rresp,
  output logic                                  s_axi_ctrl_rvalid,
  input  logic                                  s_axi_ctrl_rready
);

  // ---------------------------------------------------------------------------
  // CSR & Telemetry Signals
  // ---------------------------------------------------------------------------
  logic                      start_pulse;
  logic                      soft_rst_pulse;
  logic                      xor_swizzle_en;
  logic                      inv_fft;
  logic [9:0]                row_fft_scale_sch;
  logic [9:0]                col_fft_scale_sch;
  logic [31:0]               num_frames;
  logic [AXI_HBM_ADDR_W-1:0] plane_a_base;
  logic [AXI_HBM_ADDR_W-1:0] plane_b_base;
  logic [31:0]               lane_stride;

  logic [NUM_LANES-1:0]         lane_busy;
  logic [NUM_LANES-1:0]         lane_done;
  logic [NUM_LANES-1:0][31:0]   lane_out_frames_done;
  logic [NUM_LANES-1:0][31:0]   lane_wr_frames_done;
  logic [NUM_LANES-1:0][31:0]   lane_rd_frames_done;
  logic [NUM_LANES-1:0][15:0]   lane_wr_fifo_max;
  logic [NUM_LANES-1:0][15:0]   lane_rd_fifo_min;
  logic [NUM_LANES-1:0]         lane_axi_wr_stall;
  logic [NUM_LANES-1:0]         lane_axi_rd_stall;
  logic [NUM_LANES-1:0]         lane_out_frame_pulse;

  logic        subsys_busy, subsys_done;
  logic [31:0] total_cycles_q;
  logic [31:0] axi_wr_stall_cycles_q;
  logic [31:0] axi_rd_stall_cycles_q;
  logic [31:0] steady_frame_cycles_q;
  logic [31:0] frame_interval_cnt_q;
  logic        seen_first_out_frame_q;

  assign subsys_busy = |lane_busy;
  assign subsys_done = &lane_done;

  logic [15:0] agg_wr_fifo_max;
  logic [15:0] agg_rd_fifo_min;

  always_comb begin
    agg_wr_fifo_max = lane_wr_fifo_max[0];
    agg_rd_fifo_min = lane_rd_fifo_min[0];
    for (int unsigned l = 1; l < NUM_LANES; l++) begin
      if (lane_wr_fifo_max[l] > agg_wr_fifo_max) agg_wr_fifo_max = lane_wr_fifo_max[l];
      if (lane_rd_fifo_min[l] < agg_rd_fifo_min) agg_rd_fifo_min = lane_rd_fifo_min[l];
    end
  end

  always_ff @(posedge aclk) begin
    if (!aresetn || soft_rst_pulse || start_pulse) begin
      total_cycles_q         <= 32'd0;
      axi_wr_stall_cycles_q  <= 32'd0;
      axi_rd_stall_cycles_q  <= 32'd0;
      steady_frame_cycles_q  <= 32'd0;
      frame_interval_cnt_q   <= 32'd0;
      seen_first_out_frame_q <= 1'b0;
    end else if (subsys_busy || (|lane_out_frame_pulse)) begin
      if (subsys_busy) begin
        total_cycles_q <= total_cycles_q + 32'd1;

        if (|lane_axi_wr_stall) begin
          axi_wr_stall_cycles_q <= axi_wr_stall_cycles_q + 32'd1;
        end
        if (|lane_axi_rd_stall) begin
          axi_rd_stall_cycles_q <= axi_rd_stall_cycles_q + 32'd1;
        end
      end

      if (lane_out_frame_pulse[0]) begin
        if (seen_first_out_frame_q) begin
          steady_frame_cycles_q <= frame_interval_cnt_q + 32'd1;
        end
        seen_first_out_frame_q <= 1'b1;
        frame_interval_cnt_q   <= 32'd0;
      end else if (seen_first_out_frame_q) begin
        frame_interval_cnt_q <= frame_interval_cnt_q + 32'd1;
      end
    end
  end

  fft2d_csr #(
    .N         (N),
    .NUM_LANES (NUM_LANES)
  ) u_csr (
    .aclk                  (aclk),
    .aresetn               (aresetn),
    .s_axi_awaddr          (s_axi_ctrl_awaddr),
    .s_axi_awvalid         (s_axi_ctrl_awvalid),
    .s_axi_awready         (s_axi_ctrl_awready),
    .s_axi_wdata           (s_axi_ctrl_wdata),
    .s_axi_wstrb           (s_axi_ctrl_wstrb),
    .s_axi_wvalid          (s_axi_ctrl_wvalid),
    .s_axi_wready          (s_axi_ctrl_wready),
    .s_axi_bresp           (s_axi_ctrl_bresp),
    .s_axi_bvalid          (s_axi_ctrl_bvalid),
    .s_axi_bready          (s_axi_ctrl_bready),
    .s_axi_araddr          (s_axi_ctrl_araddr),
    .s_axi_arvalid         (s_axi_ctrl_arvalid),
    .s_axi_arready         (s_axi_ctrl_arready),
    .s_axi_rdata           (s_axi_ctrl_rdata),
    .s_axi_rresp           (s_axi_ctrl_rresp),
    .s_axi_rvalid          (s_axi_ctrl_rvalid),
    .s_axi_rready          (s_axi_ctrl_rready),
    .start_pulse_o         (start_pulse),
    .soft_rst_pulse_o      (soft_rst_pulse),
    .xor_swizzle_en_o      (xor_swizzle_en),
    .inv_fft_o             (inv_fft),
    .row_fft_scale_sch_o   (row_fft_scale_sch),
    .col_fft_scale_sch_o   (col_fft_scale_sch),
    .num_frames_o          (num_frames),
    .plane_a_base_o        (plane_a_base),
    .plane_b_base_o        (plane_b_base),
    .lane_stride_o         (lane_stride),
    .busy_i                (subsys_busy),
    .done_i                (subsys_done),
    .out_frames_done_i     (lane_out_frames_done[0]),
    .total_cycles_i        (total_cycles_q),
    .wr_frames_done_i      (lane_wr_frames_done[0]),
    .rd_frames_done_i      (lane_rd_frames_done[0]),
    .wr_fifo_max_level_i   ({16'd0, agg_wr_fifo_max}),
    .rd_fifo_min_level_i   ({16'd0, agg_rd_fifo_min}),
    .axi_wr_stall_cycles_i (axi_wr_stall_cycles_q),
    .axi_rd_stall_cycles_i (axi_rd_stall_cycles_q),
    .steady_frame_cycles_i (steady_frame_cycles_q)
  );

  // ---------------------------------------------------------------------------
  // Per-Lane Instances + Whole-Tile AXI4 Burst Arbiter
  // ---------------------------------------------------------------------------
  logic [NUM_LANES-1:0][AXI_HBM_ID_W-1:0]   lane_awid;
  logic [NUM_LANES-1:0][AXI_HBM_ADDR_W-1:0] lane_awaddr;
  logic [NUM_LANES-1:0][7:0]                lane_awlen;
  logic [NUM_LANES-1:0][2:0]                lane_awsize;
  logic [NUM_LANES-1:0][1:0]                lane_awburst;
  logic [NUM_LANES-1:0]                     lane_awvalid;
  logic [NUM_LANES-1:0]                     lane_awready;

  logic [NUM_LANES-1:0][AXI_HBM_DATA_W-1:0] lane_wdata;
  logic [NUM_LANES-1:0][AXI_HBM_STRB_W-1:0] lane_wstrb;
  logic [NUM_LANES-1:0]                     lane_wlast;
  logic [NUM_LANES-1:0]                     lane_wvalid;
  logic [NUM_LANES-1:0]                     lane_wready;

  logic [NUM_LANES-1:0][AXI_HBM_ID_W-1:0]   lane_bid;
  logic [NUM_LANES-1:0][1:0]                lane_bresp;
  logic [NUM_LANES-1:0]                     lane_bvalid;
  logic [NUM_LANES-1:0]                     lane_bready;

  logic [NUM_LANES-1:0][AXI_HBM_ID_W-1:0]   lane_arid;
  logic [NUM_LANES-1:0][AXI_HBM_ADDR_W-1:0] lane_araddr;
  logic [NUM_LANES-1:0][7:0]                lane_arlen;
  logic [NUM_LANES-1:0][2:0]                lane_arsize;
  logic [NUM_LANES-1:0][1:0]                lane_arburst;
  logic [NUM_LANES-1:0]                     lane_arvalid;
  logic [NUM_LANES-1:0]                     lane_arready;

  logic [NUM_LANES-1:0][AXI_HBM_ID_W-1:0]   lane_rid;
  logic [NUM_LANES-1:0][AXI_HBM_DATA_W-1:0] lane_rdata;
  logic [NUM_LANES-1:0][1:0]                lane_rresp;
  logic [NUM_LANES-1:0]                     lane_rlast;
  logic [NUM_LANES-1:0]                     lane_rvalid;
  logic [NUM_LANES-1:0]                     lane_rready;

  genvar l;
  generate
    for (l = 0; l < NUM_LANES; l = l + 1) begin : gen_lanes
      logic [AXI_HBM_ADDR_W-1:0] lane_plane_a_q;
      logic [AXI_HBM_ADDR_W-1:0] lane_plane_b_q;

      // Register per-lane base addresses to keep 64-bit adders off critical path
      always_ff @(posedge aclk) begin
        if (!aresetn) begin
          lane_plane_a_q <= '0;
          lane_plane_b_q <= '0;
        end else begin
          lane_plane_a_q <= plane_a_base + (AXI_HBM_ADDR_W'(l) * AXI_HBM_ADDR_W'(lane_stride));
          lane_plane_b_q <= plane_b_base + (AXI_HBM_ADDR_W'(l) * AXI_HBM_ADDR_W'(lane_stride));
        end
      end

      fft2d_lane #(
        .N               (N),
        .TILE            (TILE),
        .LANE_ID         (l),
        .MAX_OUTSTANDING (MAX_OUTSTANDING),
        .BYPASS_FFT      (BYPASS_FFT)
      ) u_lane (
        .aclk                (aclk),
        .aresetn             (aresetn),
        .soft_rst_i          (soft_rst_pulse),
        .start_i             (start_pulse),
        .xor_swizzle_en_i    (xor_swizzle_en),
        .inv_fft_i           (inv_fft),
        .row_fft_scale_sch_i (row_fft_scale_sch),
        .col_fft_scale_sch_i (col_fft_scale_sch),
        .num_frames_i        (num_frames),
        .plane_a_base_i      (lane_plane_a_q),
        .plane_b_base_i      (lane_plane_b_q),
        .s_axis_in_tdata     (s_axis_in_tdata[l]),
        .s_axis_in_tvalid    (s_axis_in_tvalid[l]),
        .s_axis_in_tready    (s_axis_in_tready[l]),
        .s_axis_in_tlast     (s_axis_in_tlast[l]),
        .m_axis_out_tdata    (m_axis_out_tdata[l]),
        .m_axis_out_tvalid   (m_axis_out_tvalid[l]),
        .m_axis_out_tready   (m_axis_out_tready[l]),
        .m_axis_out_tlast    (m_axis_out_tlast[l]),
        .m_axi_awid          (lane_awid[l]),
        .m_axi_awaddr        (lane_awaddr[l]),
        .m_axi_awlen         (lane_awlen[l]),
        .m_axi_awsize        (lane_awsize[l]),
        .m_axi_awburst       (lane_awburst[l]),
        .m_axi_awvalid       (lane_awvalid[l]),
        .m_axi_awready       (lane_awready[l]),
        .m_axi_wdata         (lane_wdata[l]),
        .m_axi_wstrb         (lane_wstrb[l]),
        .m_axi_wlast         (lane_wlast[l]),
        .m_axi_wvalid        (lane_wvalid[l]),
        .m_axi_wready        (lane_wready[l]),
        .m_axi_bid           (lane_bid[l]),
        .m_axi_bresp         (lane_bresp[l]),
        .m_axi_bvalid        (lane_bvalid[l]),
        .m_axi_bready        (lane_bready[l]),
        .m_axi_arid          (lane_arid[l]),
        .m_axi_araddr        (lane_araddr[l]),
        .m_axi_arlen         (lane_arlen[l]),
        .m_axi_arsize        (lane_arsize[l]),
        .m_axi_arburst       (lane_arburst[l]),
        .m_axi_arvalid       (lane_arvalid[l]),
        .m_axi_arready       (lane_arready[l]),
        .m_axi_rid           (lane_rid[l]),
        .m_axi_rdata         (lane_rdata[l]),
        .m_axi_rresp         (lane_rresp[l]),
        .m_axi_rlast         (lane_rlast[l]),
        .m_axi_rvalid        (lane_rvalid[l]),
        .m_axi_rready        (lane_rready[l]),
        .lane_busy_o         (lane_busy[l]),
        .lane_done_o         (lane_done[l]),
        .out_frames_done_o   (lane_out_frames_done[l]),
        .wr_frames_done_o    (lane_wr_frames_done[l]),
        .rd_frames_done_o    (lane_rd_frames_done[l]),
        .wr_fifo_max_level_o (lane_wr_fifo_max[l]),
        .rd_fifo_min_level_o (lane_rd_fifo_min[l]),
        .axi_wr_stall_o      (lane_axi_wr_stall[l]),
        .axi_rd_stall_o      (lane_axi_rd_stall[l]),
        .out_frame_pulse_o   (lane_out_frame_pulse[l])
      );
    end
  endgenerate

  axi_tile_arbiter #(
    .NUM_LANES (NUM_LANES)
  ) u_axi_tile_arbiter (
    .aclk          (aclk),
    .aresetn       (aresetn),
    .soft_rst_i    (soft_rst_pulse),
    .s_axi_awid    (lane_awid),
    .s_axi_awaddr  (lane_awaddr),
    .s_axi_awlen   (lane_awlen),
    .s_axi_awsize  (lane_awsize),
    .s_axi_awburst (lane_awburst),
    .s_axi_awvalid (lane_awvalid),
    .s_axi_awready (lane_awready),
    .s_axi_wdata   (lane_wdata),
    .s_axi_wstrb   (lane_wstrb),
    .s_axi_wlast   (lane_wlast),
    .s_axi_wvalid  (lane_wvalid),
    .s_axi_wready  (lane_wready),
    .s_axi_bid     (lane_bid),
    .s_axi_bresp   (lane_bresp),
    .s_axi_bvalid  (lane_bvalid),
    .s_axi_bready  (lane_bready),
    .s_axi_arid    (lane_arid),
    .s_axi_araddr  (lane_araddr),
    .s_axi_arlen   (lane_arlen),
    .s_axi_arsize  (lane_arsize),
    .s_axi_arburst (lane_arburst),
    .s_axi_arvalid (lane_arvalid),
    .s_axi_arready (lane_arready),
    .s_axi_rid     (lane_rid),
    .s_axi_rdata   (lane_rdata),
    .s_axi_rresp   (lane_rresp),
    .s_axi_rlast   (lane_rlast),
    .s_axi_rvalid  (lane_rvalid),
    .s_axi_rready  (lane_rready),
    .m_axi_awid    (m_axi_hbm_awid),
    .m_axi_awaddr  (m_axi_hbm_awaddr),
    .m_axi_awlen   (m_axi_hbm_awlen),
    .m_axi_awsize  (m_axi_hbm_awsize),
    .m_axi_awburst (m_axi_hbm_awburst),
    .m_axi_awvalid (m_axi_hbm_awvalid),
    .m_axi_awready (m_axi_hbm_awready),
    .m_axi_wdata   (m_axi_hbm_wdata),
    .m_axi_wstrb   (m_axi_hbm_wstrb),
    .m_axi_wlast   (m_axi_hbm_wlast),
    .m_axi_wvalid  (m_axi_hbm_wvalid),
    .m_axi_wready  (m_axi_hbm_wready),
    .m_axi_bid     (m_axi_hbm_bid),
    .m_axi_bresp   (m_axi_hbm_bresp),
    .m_axi_bvalid  (m_axi_hbm_bvalid),
    .m_axi_bready  (m_axi_hbm_bready),
    .m_axi_arid    (m_axi_hbm_arid),
    .m_axi_araddr  (m_axi_hbm_araddr),
    .m_axi_arlen   (m_axi_hbm_arlen),
    .m_axi_arsize  (m_axi_hbm_arsize),
    .m_axi_arburst (m_axi_hbm_arburst),
    .m_axi_arvalid (m_axi_hbm_arvalid),
    .m_axi_arready (m_axi_hbm_arready),
    .m_axi_rid     (m_axi_hbm_rid),
    .m_axi_rdata   (m_axi_hbm_rdata),
    .m_axi_rresp   (m_axi_hbm_rresp),
    .m_axi_rlast   (m_axi_hbm_rlast),
    .m_axi_rvalid  (m_axi_hbm_rvalid),
    .m_axi_rready  (m_axi_hbm_rready)
  );

endmodule : fft2d_hbm_subsystem
