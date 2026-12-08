`timescale 1ns/1ps
// =============================================================================
// File       : fft2d_lane.sv
// Description: Complete 1-Lane 1024x1024 2D-FFT + HBM2e Tile-Transpose Pipeline.
//              Dataflow:
//                s_axis_in -> Row FFT (xfft_1024_fixed)
//                          -> (1) uram_strip_buf (4 URAM288)
//                          -> (2) tile_transpose_fifo (4 BRAM36)
//                          -> axi_tile_wr_master -> HBM2e (2-Plane Ping-Pong)
//                          -> axi_tile_rd_master
//                          -> (3) tile_prefetch_fifo (4 BRAM36)
//                          -> (4) uram_strip_buf (4 URAM288)
//                          -> Col FFT (xfft_1024_fixed) -> m_axis_out
// =============================================================================
module fft2d_lane
  import fft2d_pkg::*;
#(
  parameter int unsigned N               = FFT2D_N_DEFAULT,
  parameter int unsigned TILE            = FFT2D_TILE_DEFAULT,
  parameter int unsigned LANE_ID         = 0,
  parameter int unsigned MAX_OUTSTANDING = 8,
  parameter bit          BYPASS_FFT      = 1'b0
) (
  input  logic                        aclk,
  input  logic                        aresetn,
  input  logic                        soft_rst_i,

  // Run Control & Configuration
  input  logic                        start_i,
  input  logic                        xor_swizzle_en_i,
  input  logic                        inv_fft_i,
  input  logic [9:0]                  row_fft_scale_sch_i,
  input  logic [9:0]                  col_fft_scale_sch_i,
  input  logic [31:0]                 num_frames_i,
  input  logic [AXI_HBM_ADDR_W-1:0]   plane_a_base_i,
  input  logic [AXI_HBM_ADDR_W-1:0]   plane_b_base_i,

  // AXI4-Stream Input (Row-major complex samples: {im[15:0], re[15:0]})
  input  logic [SAMPLE_W-1:0]         s_axis_in_tdata,
  input  logic                        s_axis_in_tvalid,
  output logic                        s_axis_in_tready,
  input  logic                        s_axis_in_tlast,

  // AXI4-Stream Output (Column-major 2D-FFT complex samples: {im[15:0], re[15:0]})
  output logic [SAMPLE_W-1:0]         m_axis_out_tdata,
  output logic                        m_axis_out_tvalid,
  input  logic                        m_axis_out_tready,
  output logic                        m_axis_out_tlast,

  // Per-Lane AXI4 HBM Master Interface (to axi_tile_arbiter)
  output logic [AXI_HBM_ID_W-1:0]     m_axi_awid,
  output logic [AXI_HBM_ADDR_W-1:0]   m_axi_awaddr,
  output logic [7:0]                  m_axi_awlen,
  output logic [2:0]                  m_axi_awsize,
  output logic [1:0]                  m_axi_awburst,
  output logic                        m_axi_awvalid,
  input  logic                        m_axi_awready,

  output logic [AXI_HBM_DATA_W-1:0]   m_axi_wdata,
  output logic [AXI_HBM_STRB_W-1:0]   m_axi_wstrb,
  output logic                        m_axi_wlast,
  output logic                        m_axi_wvalid,
  input  logic                        m_axi_wready,

  input  logic [AXI_HBM_ID_W-1:0]     m_axi_bid,
  input  logic [1:0]                  m_axi_bresp,
  input  logic                        m_axi_bvalid,
  output logic                        m_axi_bready,

  output logic [AXI_HBM_ID_W-1:0]     m_axi_arid,
  output logic [AXI_HBM_ADDR_W-1:0]   m_axi_araddr,
  output logic [7:0]                  m_axi_arlen,
  output logic [2:0]                  m_axi_arsize,
  output logic [1:0]                  m_axi_arburst,
  output logic                        m_axi_arvalid,
  input  logic                        m_axi_arready,

  input  logic [AXI_HBM_ID_W-1:0]     m_axi_rid,
  input  logic [AXI_HBM_DATA_W-1:0]   m_axi_rdata,
  input  logic [1:0]                  m_axi_rresp,
  input  logic                        m_axi_rlast,
  input  logic                        m_axi_rvalid,
  output logic                        m_axi_rready,

  // Lane Status & Telemetry
  output logic                        lane_busy_o,
  output logic                        lane_done_o,
  output logic [31:0]                 out_frames_done_o,
  output logic [31:0]                 wr_frames_done_o,
  output logic [31:0]                 rd_frames_done_o,
  output logic [15:0]                 wr_fifo_max_level_o,
  output logic [15:0]                 rd_fifo_min_level_o,
  output logic                        axi_wr_stall_o,
  output logic                        axi_rd_stall_o,
  output logic                        out_frame_pulse_o
);

  localparam int unsigned SAMPLES_PER_FRAME = N * N;
  localparam int unsigned COL_BITS          = $clog2(N);
  localparam int unsigned FRM_SMP_BITS      = $clog2(SAMPLES_PER_FRAME);

  logic rst, core_aresetn;
  assign rst          = ~aresetn | soft_rst_i;
  assign core_aresetn = aresetn & (~soft_rst_i);

  // ---------------------------------------------------------------------------
  // Input AXI-Stream Skid Slice (isolates top-level s_axis_in timing @ 400 MHz)
  // ---------------------------------------------------------------------------
  logic [SAMPLE_W-1:0] in_skid_tdata;
  logic                in_skid_tlast;
  logic                in_skid_tvalid;
  logic                in_skid_tready;

  axi_skid_slice #(.DATA_W(SAMPLE_W + 1)) u_in_axis_slice (
    .aclk    (aclk),
    .rst     (rst),
    .s_data  ({s_axis_in_tlast, s_axis_in_tdata}),
    .s_valid (s_axis_in_tvalid),
    .s_ready (s_axis_in_tready),
    .m_data  ({in_skid_tlast, in_skid_tdata}),
    .m_valid (in_skid_tvalid),
    .m_ready (in_skid_tready)
  );

  // ---------------------------------------------------------------------------
  // Lane Run State Machine & FFT Runtime Configuration Handshake
  // ---------------------------------------------------------------------------
  typedef enum logic [1:0] {
    ST_IDLE    = 2'd0,
    ST_CFG_FFT = 2'd1,
    ST_RUN     = 2'd2
  } lane_state_e;

  lane_state_e lane_state_q;
  logic        done_sticky_q;
  logic [31:0] target_frames_q;
  logic [31:0] in_frames_cnt_q;
  logic [31:0] out_frames_cnt_q;

  logic [15:0] row_cfg_tdata_q, col_cfg_tdata_q;
  logic        row_cfg_vld_q,   col_cfg_vld_q;
  logic        row_cfg_rdy,     col_cfg_rdy;
  logic        pp_start_pulse_q;

  logic [COL_BITS-1:0]     in_col_cnt_q;
  logic [FRM_SMP_BITS-1:0] in_frm_smp_cnt_q;
  logic [FRM_SMP_BITS-1:0] out_frm_smp_cnt_q;

  logic in_allow;
  assign in_allow = (lane_state_q == ST_RUN)
                 && ((target_frames_q == 32'd0) || (in_frames_cnt_q < target_frames_q));

  logic [SAMPLE_W-1:0] row_fft_s_tdata;
  logic                row_fft_s_tvalid;
  logic                row_fft_s_tready;
  logic                row_fft_s_tlast;

  assign row_fft_s_tdata  = in_skid_tdata;
  assign row_fft_s_tvalid = in_allow && in_skid_tvalid;
  assign in_skid_tready   = in_allow && row_fft_s_tready;
  // Guarantee exact 1024-sample row TLAST for xfft_1024_fixed
  assign row_fft_s_tlast  = (in_col_cnt_q == COL_BITS'(N - 1));

  logic in_smp_hs, out_smp_hs;
  assign in_smp_hs  = row_fft_s_tvalid && row_fft_s_tready;
  assign out_smp_hs = m_axis_out_tvalid && m_axis_out_tready;

  logic out_frame_last_hs;
  assign out_frame_last_hs = out_smp_hs && (out_frm_smp_cnt_q == FRM_SMP_BITS'(SAMPLES_PER_FRAME - 1));

  always_ff @(posedge aclk) begin
    if (rst) begin
      lane_state_q      <= ST_IDLE;
      done_sticky_q     <= 1'b0;
      target_frames_q   <= 32'd0;
      in_frames_cnt_q   <= 32'd0;
      out_frames_cnt_q  <= 32'd0;
      in_col_cnt_q      <= '0;
      in_frm_smp_cnt_q  <= '0;
      out_frm_smp_cnt_q <= '0;
      row_cfg_tdata_q   <= '0;
      col_cfg_tdata_q   <= '0;
      row_cfg_vld_q     <= 1'b0;
      col_cfg_vld_q     <= 1'b0;
      pp_start_pulse_q  <= 1'b0;
      out_frame_pulse_o <= 1'b0;
    end else begin
      pp_start_pulse_q  <= 1'b0;
      out_frame_pulse_o <= 1'b0;

      case (lane_state_q)
        ST_IDLE: begin
          if (start_i) begin
            done_sticky_q     <= 1'b0;
            target_frames_q   <= num_frames_i;
            in_frames_cnt_q   <= 32'd0;
            out_frames_cnt_q  <= 32'd0;
            in_col_cnt_q      <= '0;
            in_frm_smp_cnt_q  <= '0;
            out_frm_smp_cnt_q <= '0;
            row_cfg_tdata_q   <= {5'b0, row_fft_scale_sch_i, ~inv_fft_i};
            col_cfg_tdata_q   <= {5'b0, col_fft_scale_sch_i, ~inv_fft_i};
            row_cfg_vld_q     <= ~BYPASS_FFT;
            col_cfg_vld_q     <= ~BYPASS_FFT;
            pp_start_pulse_q  <= 1'b1;
            lane_state_q      <= BYPASS_FFT ? ST_RUN : ST_CFG_FFT;
          end
        end

        ST_CFG_FFT: begin
          if (row_cfg_vld_q && row_cfg_rdy) row_cfg_vld_q <= 1'b0;
          if (col_cfg_vld_q && col_cfg_rdy) col_cfg_vld_q <= 1'b0;
          if ((!row_cfg_vld_q || row_cfg_rdy) && (!col_cfg_vld_q || col_cfg_rdy)) begin
            lane_state_q <= ST_RUN;
          end
        end

        ST_RUN: begin
          if (in_smp_hs) begin
            in_col_cnt_q <= (in_col_cnt_q == COL_BITS'(N - 1)) ? '0 : (in_col_cnt_q + 1'b1);
            if (in_frm_smp_cnt_q == FRM_SMP_BITS'(SAMPLES_PER_FRAME - 1)) begin
              in_frm_smp_cnt_q <= '0;
              in_frames_cnt_q  <= in_frames_cnt_q + 32'd1;
            end else begin
              in_frm_smp_cnt_q <= in_frm_smp_cnt_q + 1'b1;
            end
          end

          if (out_smp_hs) begin
            if (out_frm_smp_cnt_q == FRM_SMP_BITS'(SAMPLES_PER_FRAME - 1)) begin
              out_frm_smp_cnt_q <= '0;
              out_frames_cnt_q  <= out_frames_cnt_q + 32'd1;
              out_frame_pulse_o <= 1'b1;
              if ((target_frames_q != 32'd0) && ((out_frames_cnt_q + 32'd1) == target_frames_q)) begin
                lane_state_q  <= ST_IDLE;
                done_sticky_q <= 1'b1;
              end
            end else begin
              out_frm_smp_cnt_q <= out_frm_smp_cnt_q + 1'b1;
            end
          end
        end

        default: lane_state_q <= ST_IDLE;
      endcase
    end
  end

  assign lane_busy_o       = (lane_state_q != ST_IDLE);
  assign lane_done_o       = done_sticky_q;
  assign out_frames_done_o = out_frames_cnt_q;

  // ---------------------------------------------------------------------------
  // Stage 0: Row 1D-FFT (AMD xfft_1024_fixed, Natural Order, Non-Realtime)
  // ---------------------------------------------------------------------------
  logic [SAMPLE_W-1:0] row_fft_m_tdata;
  logic                row_fft_m_tvalid;
  logic                row_fft_m_tready;
  logic                row_fft_m_tlast;

  generate
    if (BYPASS_FFT || (N != 1024)) begin : gen_bypass_row_fft
      assign row_cfg_rdy      = 1'b1;
      assign row_fft_m_tdata  = row_fft_s_tdata;
      assign row_fft_m_tvalid = row_fft_s_tvalid;
      assign row_fft_s_tready = row_fft_m_tready;
      assign row_fft_m_tlast  = row_fft_s_tlast;
    end else begin : gen_row_xfft
      xfft_1024_fixed u_row_fft (
        .aclk                        (aclk),
        .aclken                      (1'b1),
        .aresetn                     (core_aresetn),
        .s_axis_config_tdata         (row_cfg_tdata_q),
        .s_axis_config_tvalid        (row_cfg_vld_q),
        .s_axis_config_tready        (row_cfg_rdy),
        .s_axis_data_tdata           (row_fft_s_tdata),
        .s_axis_data_tvalid          (row_fft_s_tvalid),
        .s_axis_data_tready          (row_fft_s_tready),
        .s_axis_data_tlast           (row_fft_s_tlast),
        .m_axis_data_tdata           (row_fft_m_tdata),
        .m_axis_data_tvalid          (row_fft_m_tvalid),
        .m_axis_data_tready          (row_fft_m_tready),
        .m_axis_data_tlast           (row_fft_m_tlast),
        .event_frame_started         (),
        .event_tlast_unexpected      (),
        .event_tlast_missing         (),
        .event_status_channel_halt   (),
        .event_data_in_channel_halt  (),
        .event_data_out_channel_halt ()
      );
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // Stage (1): 32-Row Strip Buffer (4 URAM288, INPUT_PACKED_64 = 0)
  // ---------------------------------------------------------------------------
  logic [SAMPLE_W-1:0] strip1_m_tdata;
  logic                strip1_m_tvalid;
  logic                strip1_m_tready;
  logic                strip1_m_tlast;

  uram_strip_buf #(
    .N               (N),
    .TILE            (TILE),
    .INPUT_PACKED_64 (1'b0)
  ) u_row_strip_buf (
    .aclk       (aclk),
    .aresetn    (aresetn),
    .soft_rst_i (soft_rst_i),
    .s_tdata    (row_fft_m_tdata),
    .s_tvalid   (row_fft_m_tvalid),
    .s_tready   (row_fft_m_tready),
    .m_tdata    (strip1_m_tdata),
    .m_tvalid   (strip1_m_tvalid),
    .m_tready   (strip1_m_tready),
    .m_tlast    (strip1_m_tlast)
  );

  // ---------------------------------------------------------------------------
  // Stage (2): Tile Transpose Write FIFO (8 x RAMB18 = 4 BRAM36)
  // ---------------------------------------------------------------------------
  logic                      wr_fifo_tile_avail;
  logic                      wr_fifo_tile_claim;
  logic [AXI_HBM_DATA_W-1:0] wr_fifo_m_tdata;
  logic                      wr_fifo_m_tvalid;
  logic                      wr_fifo_m_tready;
  logic                      wr_fifo_m_tlast;
  logic [15:0]               wr_fifo_level_beats;

  tile_transpose_fifo #(
    .TILE (TILE)
  ) u_wr_transpose_fifo (
    .aclk               (aclk),
    .aresetn            (aresetn),
    .soft_rst_i         (soft_rst_i),
    .s_tdata            (strip1_m_tdata),
    .s_tvalid           (strip1_m_tvalid),
    .s_tready           (strip1_m_tready),
    .s_tlast            (strip1_m_tlast),
    .tile_avail_o       (wr_fifo_tile_avail),
    .tile_claim_i       (wr_fifo_tile_claim),
    .m_tdata            (wr_fifo_m_tdata),
    .m_tvalid           (wr_fifo_m_tvalid),
    .m_tready           (wr_fifo_m_tready),
    .m_tlast            (wr_fifo_m_tlast),
    .fifo_level_beats_o (wr_fifo_level_beats)
  );

  // ---------------------------------------------------------------------------
  // 2-Plane Ping-Pong Frame Controller + AXI4 Tile Write / Read Masters
  // ---------------------------------------------------------------------------
  logic                      wr_frame_start, wr_frame_busy, wr_frame_done;
  logic                      rd_frame_start, rd_frame_busy, rd_frame_done;
  logic [AXI_HBM_ADDR_W-1:0] wr_plane_base,  rd_plane_base;

  frame_pingpong_ctrl u_pingpong_ctrl (
    .aclk             (aclk),
    .aresetn          (aresetn),
    .soft_rst_i       (soft_rst_i),
    .start_i          (pp_start_pulse_q),
    .num_frames_i     (target_frames_q),
    .base_plane_a_i   (plane_a_base_i),
    .base_plane_b_i   (plane_b_base_i),
    .wr_frame_start_o (wr_frame_start),
    .wr_plane_base_o  (wr_plane_base),
    .wr_frame_busy_i  (wr_frame_busy),
    .wr_frame_done_i  (wr_frame_done),
    .rd_frame_start_o (rd_frame_start),
    .rd_plane_base_o  (rd_plane_base),
    .rd_frame_busy_i  (rd_frame_busy),
    .rd_frame_done_i  (rd_frame_done),
    .wr_frames_done_o (wr_frames_done_o),
    .rd_frames_done_o (rd_frames_done_o)
  );

  axi_tile_wr_master #(
    .N               (N),
    .TILE            (TILE),
    .LANE_ID         (LANE_ID),
    .MAX_OUTSTANDING (MAX_OUTSTANDING)
  ) u_axi_wr_master (
    .aclk              (aclk),
    .aresetn           (aresetn),
    .soft_rst_i        (soft_rst_i),
    .xor_swizzle_en_i  (xor_swizzle_en_i),
    .wr_frame_start_i  (wr_frame_start),
    .wr_plane_base_i   (wr_plane_base),
    .wr_frame_busy_o   (wr_frame_busy),
    .wr_frame_done_o   (wr_frame_done),
    .fifo_tile_avail_i (wr_fifo_tile_avail),
    .fifo_tile_claim_o (wr_fifo_tile_claim),
    .fifo_tdata_i      (wr_fifo_m_tdata),
    .fifo_tvalid_i     (wr_fifo_m_tvalid),
    .fifo_tready_o     (wr_fifo_m_tready),
    .fifo_tlast_i      (wr_fifo_m_tlast),
    .m_axi_awid        (m_axi_awid),
    .m_axi_awaddr      (m_axi_awaddr),
    .m_axi_awlen       (m_axi_awlen),
    .m_axi_awsize      (m_axi_awsize),
    .m_axi_awburst     (m_axi_awburst),
    .m_axi_awvalid     (m_axi_awvalid),
    .m_axi_awready     (m_axi_awready),
    .m_axi_wdata       (m_axi_wdata),
    .m_axi_wstrb       (m_axi_wstrb),
    .m_axi_wlast       (m_axi_wlast),
    .m_axi_wvalid      (m_axi_wvalid),
    .m_axi_wready      (m_axi_wready),
    .m_axi_bid         (m_axi_bid),
    .m_axi_bresp       (m_axi_bresp),
    .m_axi_bvalid      (m_axi_bvalid),
    .m_axi_bready      (m_axi_bready),
    .axi_wr_stall_o    (axi_wr_stall_o)
  );

  logic                      rd_fifo_can_reserve;
  logic                      rd_fifo_tile_reserve;
  logic [AXI_HBM_DATA_W-1:0] rd_fifo_s_tdata;
  logic                      rd_fifo_s_tvalid;
  logic                      rd_fifo_s_tready;

  axi_tile_rd_master #(
    .N               (N),
    .TILE            (TILE),
    .LANE_ID         (LANE_ID),
    .MAX_OUTSTANDING (MAX_OUTSTANDING)
  ) u_axi_rd_master (
    .aclk                (aclk),
    .aresetn             (aresetn),
    .soft_rst_i          (soft_rst_i),
    .xor_swizzle_en_i    (xor_swizzle_en_i),
    .rd_frame_start_i    (rd_frame_start),
    .rd_plane_base_i     (rd_plane_base),
    .rd_frame_busy_o     (rd_frame_busy),
    .rd_frame_done_o     (rd_frame_done),
    .fifo_can_reserve_i  (rd_fifo_can_reserve),
    .fifo_tile_reserve_o (rd_fifo_tile_reserve),
    .fifo_tdata_o        (rd_fifo_s_tdata),
    .fifo_tvalid_o       (rd_fifo_s_tvalid),
    .fifo_tready_i       (rd_fifo_s_tready),
    .m_axi_arid          (m_axi_arid),
    .m_axi_araddr        (m_axi_araddr),
    .m_axi_arlen         (m_axi_arlen),
    .m_axi_arsize        (m_axi_arsize),
    .m_axi_arburst       (m_axi_arburst),
    .m_axi_arvalid       (m_axi_arvalid),
    .m_axi_arready       (m_axi_arready),
    .m_axi_rid           (m_axi_rid),
    .m_axi_rdata         (m_axi_rdata),
    .m_axi_rresp         (m_axi_rresp),
    .m_axi_rlast         (m_axi_rlast),
    .m_axi_rvalid        (m_axi_rvalid),
    .m_axi_rready        (m_axi_rready),
    .axi_rd_stall_o      (axi_rd_stall_o)
  );

  // ---------------------------------------------------------------------------
  // Stage (3): Tile Read Prefetch FIFO (512 x 256-bit = 4 BRAM36)
  // ---------------------------------------------------------------------------
  logic [WORD64_W-1:0] rd_fifo_m_tdata;
  logic                rd_fifo_m_tvalid;
  logic                rd_fifo_m_tready;
  logic [15:0]         rd_fifo_level_beats;

  tile_prefetch_fifo #(
    .TILE (TILE)
  ) u_rd_prefetch_fifo (
    .aclk               (aclk),
    .aresetn            (aresetn),
    .soft_rst_i         (soft_rst_i),
    .can_reserve_tile_o (rd_fifo_can_reserve),
    .tile_reserve_i     (rd_fifo_tile_reserve),
    .s_tdata            (rd_fifo_s_tdata),
    .s_tvalid           (rd_fifo_s_tvalid),
    .s_tready           (rd_fifo_s_tready),
    .m_tdata            (rd_fifo_m_tdata),
    .m_tvalid           (rd_fifo_m_tvalid),
    .m_tready           (rd_fifo_m_tready),
    .fifo_level_beats_o (rd_fifo_level_beats)
  );

  // ---------------------------------------------------------------------------
  // Stage (4): Column-Reorder Buffer (4 URAM288, INPUT_PACKED_64 = 1)
  // ---------------------------------------------------------------------------
  logic [SAMPLE_W-1:0] strip4_m_tdata;
  logic                strip4_m_tvalid;
  logic                strip4_m_tready;
  logic                strip4_m_tlast;

  uram_strip_buf #(
    .N               (N),
    .TILE            (TILE),
    .INPUT_PACKED_64 (1'b1)
  ) u_col_strip_buf (
    .aclk       (aclk),
    .aresetn    (aresetn),
    .soft_rst_i (soft_rst_i),
    .s_tdata    (rd_fifo_m_tdata),
    .s_tvalid   (rd_fifo_m_tvalid),
    .s_tready   (rd_fifo_m_tready),
    .m_tdata    (strip4_m_tdata),
    .m_tvalid   (strip4_m_tvalid),
    .m_tready   (strip4_m_tready),
    .m_tlast    (strip4_m_tlast)
  );

  // ---------------------------------------------------------------------------
  // Stage (5): Column 1D-FFT (AMD xfft_1024_fixed) + Output AXI-Stream Skid Slice
  // ---------------------------------------------------------------------------
  logic [SAMPLE_W-1:0] col_fft_m_tdata;
  logic                col_fft_m_tvalid;
  logic                col_fft_m_tready;
  logic                col_fft_m_tlast;

  generate
    if (BYPASS_FFT || (N != 1024)) begin : gen_bypass_col_fft
      assign col_cfg_rdy      = 1'b1;
      assign col_fft_m_tdata  = strip4_m_tdata;
      assign col_fft_m_tvalid = strip4_m_tvalid;
      assign strip4_m_tready  = col_fft_m_tready;
      assign col_fft_m_tlast  = strip4_m_tlast;
    end else begin : gen_col_xfft
      xfft_1024_fixed u_col_fft (
        .aclk                        (aclk),
        .aclken                      (1'b1),
        .aresetn                     (core_aresetn),
        .s_axis_config_tdata         (col_cfg_tdata_q),
        .s_axis_config_tvalid        (col_cfg_vld_q),
        .s_axis_config_tready        (col_cfg_rdy),
        .s_axis_data_tdata           (strip4_m_tdata),
        .s_axis_data_tvalid          (strip4_m_tvalid),
        .s_axis_data_tready          (strip4_m_tready),
        .s_axis_data_tlast           (strip4_m_tlast),
        .m_axis_data_tdata           (col_fft_m_tdata),
        .m_axis_data_tvalid          (col_fft_m_tvalid),
        .m_axis_data_tready          (col_fft_m_tready),
        .m_axis_data_tlast           (col_fft_m_tlast),
        .event_frame_started         (),
        .event_tlast_unexpected      (),
        .event_tlast_missing         (),
        .event_status_channel_halt   (),
        .event_data_in_channel_halt  (),
        .event_data_out_channel_halt ()
      );
    end
  endgenerate

  axi_skid_slice #(.DATA_W(SAMPLE_W + 1)) u_out_axis_slice (
    .aclk    (aclk),
    .rst     (rst),
    .s_data  ({col_fft_m_tlast, col_fft_m_tdata}),
    .s_valid (col_fft_m_tvalid),
    .s_ready (col_fft_m_tready),
    .m_data  ({m_axis_out_tlast, m_axis_out_tdata}),
    .m_valid (m_axis_out_tvalid),
    .m_ready (m_axis_out_tready)
  );

  // ---------------------------------------------------------------------------
  // Per-Lane FIFO Watermark Telemetry
  //   - wr_fifo_max_level_o: peak beats in (2) tile_transpose_fifo
  //   - rd_fifo_min_level_o: min beats in (3) tile_prefetch_fifo during steady
  //     active column streaming (after Strip 0 drain starts + 1024 warm-up clocks,
  //     before final HBM read frame completes)
  // ---------------------------------------------------------------------------
  logic [15:0] wr_max_q;
  logic [15:0] rd_min_q;
  logic [10:0] col_warmup_cnt_q;
  logic        rd_steady_mon_active;

  assign rd_steady_mon_active = (lane_state_q == ST_RUN)
                             && rd_frame_busy
                             && strip4_m_tvalid
                             && (col_warmup_cnt_q == 11'd1024);

  always_ff @(posedge aclk) begin
    if (rst || start_i) begin
      wr_max_q         <= 16'd0;
      rd_min_q         <= 16'hFFFF;
      col_warmup_cnt_q <= 11'd0;
    end else if (lane_state_q == ST_RUN) begin
      if (wr_fifo_level_beats > wr_max_q) begin
        wr_max_q <= wr_fifo_level_beats;
      end
      if (strip4_m_tvalid && strip4_m_tready && (col_warmup_cnt_q < 11'd1024)) begin
        col_warmup_cnt_q <= col_warmup_cnt_q + 11'd1;
      end
      if (rd_steady_mon_active && (rd_fifo_level_beats < rd_min_q)) begin
        rd_min_q <= rd_fifo_level_beats;
      end
    end
  end

  assign wr_fifo_max_level_o = wr_max_q;
  assign rd_fifo_min_level_o = (rd_min_q == 16'hFFFF) ? 16'd0 : rd_min_q;

  logic _unused_ok;
  assign _unused_ok = &{1'b0, in_skid_tlast, row_fft_m_tlast};

endmodule : fft2d_lane
