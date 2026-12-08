`timescale 1ns/1ps
// =============================================================================
// File       : axi_tile_wr_master.sv
// Description: AXI4 4KiB Tile Burst Write Master (128 beats x 256b = 4 KiB).
//              - Iterates y = 0..NT-1 (outer), x = 0..NT-1 (inner) per frame.
//              - Supports runtime-selectable xor_swizzle_en:
//                  0: tile_offset = ((x << NT_BITS) | y) << TILE_BYTES_LOG2
//                  1: tile_offset = ((x << NT_BITS) | (y ^ x ^ lane_ofs)) << TILE_BYTES_LOG2
//              - Supports multiple outstanding AW/B bursts and waits for all
//                TOTAL_TILES (1,024) BVALID responses before asserting wr_frame_done_o!
// =============================================================================
module axi_tile_wr_master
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
  input  logic                        wr_frame_start_i,
  input  logic [AXI_HBM_ADDR_W-1:0]   wr_plane_base_i,
  output logic                        wr_frame_busy_o,
  output logic                        wr_frame_done_o,

  // Interface from (2) tile_transpose_fifo
  input  logic                        fifo_tile_avail_i,
  output logic                        fifo_tile_claim_o,
  input  logic [AXI_HBM_DATA_W-1:0]   fifo_tdata_i,
  input  logic                        fifo_tvalid_i,
  output logic                        fifo_tready_o,
  input  logic                        fifo_tlast_i,

  // AXI4 Master Write Channels (256-bit @ 400 MHz)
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

  // Telemetry
  output logic                        axi_wr_stall_o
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
  // ---------------------------------------------------------------------------
  logic                      active_q;
  logic [AXI_HBM_ADDR_W-1:0] plane_base_q;
  logic [CNT_W-1:0]          launched_cnt_q;
  logic [CNT_W-1:0]          aw_cnt_q;
  logic [CNT_W-1:0]          w_cnt_q;
  logic [CNT_W-1:0]          b_cnt_q;

  logic [CNT_W-1:0] b_outstanding;
  logic [CNT_W-1:0] w_pending;
  logic             can_launch_tile;
  logic             do_launch_tile;
  logic             aw_hs, w_last_hs, b_hs;

  assign b_outstanding   = launched_cnt_q - b_cnt_q;
  assign w_pending       = launched_cnt_q - w_cnt_q;

  assign can_launch_tile = active_q
                        && (launched_cnt_q < CNT_W'(TOTAL_TILES))
                        && (b_outstanding  < CNT_W'(MAX_OUTSTANDING))
                        && (w_pending      < CNT_W'(4))
                        && fifo_tile_avail_i;

  assign do_launch_tile    = can_launch_tile;
  assign fifo_tile_claim_o = do_launch_tile;

  assign aw_hs     = m_axi_awvalid && m_axi_awready;
  assign w_last_hs = m_axi_wvalid  && m_axi_wready && m_axi_wlast;
  assign b_hs      = m_axi_bvalid  && m_axi_bready;

  logic all_done_now;
  assign all_done_now = active_q
                     && (aw_cnt_q == CNT_W'(TOTAL_TILES))
                     && (w_cnt_q  == CNT_W'(TOTAL_TILES))
                     && ((b_cnt_q + (b_hs ? CNT_W'(1) : '0)) == CNT_W'(TOTAL_TILES));

  always_ff @(posedge aclk) begin
    if (rst) begin
      active_q        <= 1'b0;
      plane_base_q    <= '0;
      launched_cnt_q  <= '0;
      aw_cnt_q        <= '0;
      w_cnt_q         <= '0;
      b_cnt_q         <= '0;
      wr_frame_done_o <= 1'b0;
    end else begin
      wr_frame_done_o <= 1'b0;

      if (!active_q) begin
        if (wr_frame_start_i) begin
          active_q       <= 1'b1;
          plane_base_q   <= wr_plane_base_i;
          launched_cnt_q <= '0;
          aw_cnt_q       <= '0;
          w_cnt_q        <= '0;
          b_cnt_q        <= '0;
        end
      end else begin
        if (do_launch_tile) begin
          launched_cnt_q <= launched_cnt_q + 1'b1;
        end
        if (aw_hs) begin
          aw_cnt_q <= aw_cnt_q + 1'b1;
        end
        if (w_last_hs) begin
          w_cnt_q <= w_cnt_q + 1'b1;
        end
        if (b_hs) begin
          b_cnt_q <= b_cnt_q + 1'b1;
        end

        if (all_done_now) begin
          active_q        <= 1'b0;
          wr_frame_done_o <= 1'b1;
        end
      end
    end
  end

  assign wr_frame_busy_o = active_q;

  // ---------------------------------------------------------------------------
  // AW Address Calculation: y = outer [2*NT_BITS-1:NT_BITS], x = inner [NT_BITS-1:0]
  // ---------------------------------------------------------------------------
  logic [NT_BITS-1:0]        aw_x, aw_y, aw_y_phys, lane_ofs;
  logic [AXI_HBM_ADDR_W-1:0] tile_byte_offset;

  assign aw_x             = aw_cnt_q[NT_BITS-1:0];
  assign aw_y             = aw_cnt_q[NT_BITS +: NT_BITS];
  assign lane_ofs         = NT_BITS'(LANE_ID);
  assign aw_y_phys        = xor_swizzle_en_i ? (aw_y ^ aw_x ^ lane_ofs) : aw_y;
  assign tile_byte_offset = AXI_HBM_ADDR_W'({aw_x, aw_y_phys}) << TILE_BYTES_LOG2;

  assign m_axi_awid    = AXI_HBM_ID_W'(LANE_ID);
  assign m_axi_awaddr  = plane_base_q + tile_byte_offset;
  assign m_axi_awlen   = 8'(BEATS_PER_TILE - 1);
  assign m_axi_awsize  = AXI_SIZE_32B;
  assign m_axi_awburst = AXI_BURST_INCR;
  assign m_axi_awvalid = active_q && (aw_cnt_q < launched_cnt_q);

  // ---------------------------------------------------------------------------
  // W Data & B Response Channels
  // ---------------------------------------------------------------------------
  logic w_allow;
  assign w_allow       = active_q && (w_cnt_q < launched_cnt_q);
  assign m_axi_wdata   = fifo_tdata_i;
  assign m_axi_wstrb   = {AXI_HBM_STRB_W{1'b1}};
  assign m_axi_wlast   = fifo_tlast_i;
  assign m_axi_wvalid  = w_allow && fifo_tvalid_i;
  assign fifo_tready_o = w_allow && m_axi_wready;

  assign m_axi_bready  = 1'b1;

  assign axi_wr_stall_o = (m_axi_awvalid && !m_axi_awready) || (m_axi_wvalid && !m_axi_wready);

  // Unused signal tie-offs
  logic _unused_ok;
  assign _unused_ok = &{1'b0, m_axi_bid, m_axi_bresp};

endmodule : axi_tile_wr_master
