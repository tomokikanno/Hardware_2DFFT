`timescale 1ns/1ps
// =============================================================================
// File       : axi_tile_rd_master.sv
// Description: AXI4 4KiB Tile Burst Read Master (128 beats x 256b = 4 KiB).
//              - Iterates x = 0..NT-1 (outer), y = 0..NT-1 (inner) per frame.
//              - Computes exact same tile_offset as axi_tile_wr_master:
//                  0: tile_offset = ((x << NT_BITS) | y) << TILE_BYTES_LOG2
//                  1: tile_offset = ((x << NT_BITS) | (y ^ x ^ lane_ofs)) << TILE_BYTES_LOG2
//              - Reserves tile slots in (3) tile_prefetch_fifo before issuing AR
//                to maintain >=2-tile prefetch with zero overflow!
// =============================================================================
module axi_tile_rd_master
  import fft2d_pkg::*;
#(
  parameter int unsigned N               = FFT2D_N_DEFAULT,
  parameter int unsigned TILE            = FFT2D_TILE_DEFAULT,
  parameter int unsigned LANE_ID         = 0,
  parameter int unsigned MAX_OUTSTANDING = 8
) (
  input  logic                        aclk,
  input  logic                        aresetn,
  input  logic                        soft_rst_i,

  // Configuration & Frame Ping-Pong Control
  input  logic                        xor_swizzle_en_i,
  input  logic                        rd_frame_start_i,
  input  logic [AXI_HBM_ADDR_W-1:0]   rd_plane_base_i,
  output logic                        rd_frame_busy_o,
  output logic                        rd_frame_done_o,

  // Interface to (3) tile_prefetch_fifo
  input  logic                        fifo_can_reserve_i,
  output logic                        fifo_tile_reserve_o,
  output logic [AXI_HBM_DATA_W-1:0]   fifo_tdata_o,
  output logic                        fifo_tvalid_o,
  input  logic                        fifo_tready_i,

  // AXI4 Master Read Channels (256-bit @ 400 MHz)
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

  // Telemetry
  output logic                        axi_rd_stall_o
);

  localparam int unsigned NT              = N / TILE;                    // 32
  localparam int unsigned NT_BITS         = $clog2(NT);                  // 5
  localparam int unsigned TOTAL_TILES     = NT * NT;                     // 1024
  localparam int unsigned CNT_W           = $clog2(TOTAL_TILES) + 1;     // 11
  localparam int unsigned BEATS_PER_TILE  = (TILE * TILE) / SAMPLES_PER_BEAT; // 128
  localparam int unsigned TILE_BYTES      = TILE * TILE * (SAMPLE_W / 8);     // 4096
  localparam int unsigned TILE_BYTES_LOG2 = $clog2(TILE_BYTES);               // 12

  logic rst;
  assign rst = ~aresetn | soft_rst_i;

  // ---------------------------------------------------------------------------
  // Frame & Tile Burst Counters
  //   Hold arvalid steady once asserted (AXI4 handshake stability rule):
  //   reserve 1 slot in tile_prefetch_fifo when launching ar_pending_q.
  // ---------------------------------------------------------------------------
  logic                      active_q;
  logic [AXI_HBM_ADDR_W-1:0] plane_base_q;
  logic                      ar_pending_q;
  logic [CNT_W-1:0]          ar_cnt_q;
  logic [CNT_W-1:0]          r_cnt_q;

  logic [CNT_W-1:0] r_outstanding;
  logic             can_launch_ar;
  logic             ar_hs, r_last_hs;

  assign r_outstanding = (ar_cnt_q + (ar_pending_q ? CNT_W'(1) : '0)) - r_cnt_q;

  assign ar_hs     = m_axi_arvalid && m_axi_arready;
  assign r_last_hs = m_axi_rvalid  && m_axi_rready && m_axi_rlast;

  assign can_launch_ar = active_q
                      && (!ar_pending_q || ar_hs)
                      && ((ar_cnt_q + (ar_pending_q ? CNT_W'(1) : '0)) < CNT_W'(TOTAL_TILES))
                      && (r_outstanding < CNT_W'(MAX_OUTSTANDING))
                      && fifo_can_reserve_i;

  assign fifo_tile_reserve_o = can_launch_ar;

  logic all_done_now;
  assign all_done_now = active_q
                     && (ar_cnt_q == CNT_W'(TOTAL_TILES))
                     && (!ar_pending_q)
                     && ((r_cnt_q + (r_last_hs ? CNT_W'(1) : '0)) == CNT_W'(TOTAL_TILES));

  always_ff @(posedge aclk) begin
    if (rst) begin
      active_q        <= 1'b0;
      plane_base_q    <= '0;
      ar_pending_q    <= 1'b0;
      ar_cnt_q        <= '0;
      r_cnt_q         <= '0;
      rd_frame_done_o <= 1'b0;
    end else begin
      rd_frame_done_o <= 1'b0;

      if (!active_q) begin
        if (rd_frame_start_i) begin
          active_q     <= 1'b1;
          plane_base_q <= rd_plane_base_i;
          ar_pending_q <= 1'b0;
          ar_cnt_q     <= '0;
          r_cnt_q      <= '0;
        end
      end else begin
        if (ar_hs) begin
          ar_cnt_q <= ar_cnt_q + 1'b1;
        end

        if (can_launch_ar) begin
          ar_pending_q <= 1'b1;
        end else if (ar_hs) begin
          ar_pending_q <= 1'b0;
        end

        if (r_last_hs) begin
          r_cnt_q <= r_cnt_q + 1'b1;
        end

        if (all_done_now) begin
          active_q        <= 1'b0;
          rd_frame_done_o <= 1'b1;
        end
      end
    end
  end

  assign rd_frame_busy_o = active_q;

  // ---------------------------------------------------------------------------
  // AR Address Calculation: x = outer [2*NT_BITS-1:NT_BITS], y = inner [NT_BITS-1:0]
  // ---------------------------------------------------------------------------
  logic [NT_BITS-1:0]        ar_x, ar_y, ar_y_phys, lane_ofs;
  logic [AXI_HBM_ADDR_W-1:0] tile_byte_offset;

  assign ar_y             = ar_cnt_q[NT_BITS-1:0];
  assign ar_x             = ar_cnt_q[NT_BITS +: NT_BITS];
  assign lane_ofs         = NT_BITS'(LANE_ID);
  assign ar_y_phys        = xor_swizzle_en_i ? (ar_y ^ ar_x ^ lane_ofs) : ar_y;
  assign tile_byte_offset = AXI_HBM_ADDR_W'({ar_x, ar_y_phys}) << TILE_BYTES_LOG2;

  assign m_axi_arid    = AXI_HBM_ID_W'(LANE_ID);
  assign m_axi_araddr  = plane_base_q + tile_byte_offset;
  assign m_axi_arlen   = 8'(BEATS_PER_TILE - 1);
  assign m_axi_arsize  = AXI_SIZE_32B;
  assign m_axi_arburst = AXI_BURST_INCR;
  assign m_axi_arvalid = active_q && ar_pending_q;

  // ---------------------------------------------------------------------------
  // R Data Channel -> tile_prefetch_fifo
  // ---------------------------------------------------------------------------
  assign fifo_tdata_o  = m_axi_rdata;
  assign fifo_tvalid_o = m_axi_rvalid;
  assign m_axi_rready  = fifo_tready_i;

  assign axi_rd_stall_o = (m_axi_arvalid && !m_axi_arready);

  // Unused signal tie-offs
  logic _unused_ok;
  assign _unused_ok = &{1'b0, m_axi_rid, m_axi_rresp};

endmodule : axi_tile_rd_master
