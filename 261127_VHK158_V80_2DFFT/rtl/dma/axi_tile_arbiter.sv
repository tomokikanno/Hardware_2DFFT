`timescale 1ns/1ps
// =============================================================================
// File       : axi_tile_arbiter.sv
// Description: Multi-Lane Whole-Tile (4 KiB = 128-beat) AXI4 Burst Arbiter
//              with Integrated 5-Channel Full-Throughput Skid Register Slices
//              for 400 MHz Timing Closure on Versal HBM_NMU.
//              - Write: Round-robin locks AW + all 128 W beats of granted lane
//                together (zero W-data interleaving); routes B back by BID.
//              - Read : Round-robin issues AR with ARID = lane_id; routes R by RID.
// =============================================================================
module axi_skid_slice #(
  parameter int unsigned DATA_W = 32
) (
  input  logic              aclk,
  input  logic              rst,
  input  logic [DATA_W-1:0] s_data,
  input  logic              s_valid,
  output logic              s_ready,
  output logic [DATA_W-1:0] m_data,
  output logic              m_valid,
  input  logic              m_ready
);
  logic              m_valid_q, skid_valid_q;
  logic [DATA_W-1:0] m_data_q,  skid_data_q;

  assign s_ready = ~skid_valid_q;
  assign m_valid = m_valid_q;
  assign m_data  = m_data_q;

  always_ff @(posedge aclk) begin
    if (rst) begin
      m_valid_q    <= 1'b0;
      skid_valid_q <= 1'b0;
      m_data_q     <= '0;
      skid_data_q  <= '0;
    end else begin
      if (s_valid && s_ready) begin
        if (m_valid_q && !m_ready) begin
          skid_valid_q <= 1'b1;
          skid_data_q  <= s_data;
        end else begin
          m_valid_q <= 1'b1;
          m_data_q  <= s_data;
        end
      end else if (m_ready) begin
        if (skid_valid_q) begin
          m_valid_q    <= 1'b1;
          m_data_q     <= skid_data_q;
          skid_valid_q <= 1'b0;
        end else begin
          m_valid_q <= 1'b0;
        end
      end
    end
  end
endmodule : axi_skid_slice


module axi_tile_arbiter
  import fft2d_pkg::*;
#(
  parameter int unsigned NUM_LANES = 1
) (
  input  logic                                    aclk,
  input  logic                                    aresetn,
  input  logic                                    soft_rst_i,

  // Per-lane AXI4 Slave Interfaces (from axi_tile_wr_master / axi_tile_rd_master)
  input  logic [NUM_LANES-1:0][AXI_HBM_ID_W-1:0]   s_axi_awid,
  input  logic [NUM_LANES-1:0][AXI_HBM_ADDR_W-1:0] s_axi_awaddr,
  input  logic [NUM_LANES-1:0][7:0]                s_axi_awlen,
  input  logic [NUM_LANES-1:0][2:0]                s_axi_awsize,
  input  logic [NUM_LANES-1:0][1:0]                s_axi_awburst,
  input  logic [NUM_LANES-1:0]                     s_axi_awvalid,
  output logic [NUM_LANES-1:0]                     s_axi_awready,

  input  logic [NUM_LANES-1:0][AXI_HBM_DATA_W-1:0] s_axi_wdata,
  input  logic [NUM_LANES-1:0][AXI_HBM_STRB_W-1:0] s_axi_wstrb,
  input  logic [NUM_LANES-1:0]                     s_axi_wlast,
  input  logic [NUM_LANES-1:0]                     s_axi_wvalid,
  output logic [NUM_LANES-1:0]                     s_axi_wready,

  output logic [NUM_LANES-1:0][AXI_HBM_ID_W-1:0]   s_axi_bid,
  output logic [NUM_LANES-1:0][1:0]                s_axi_bresp,
  output logic [NUM_LANES-1:0]                     s_axi_bvalid,
  input  logic [NUM_LANES-1:0]                     s_axi_bready,

  input  logic [NUM_LANES-1:0][AXI_HBM_ID_W-1:0]   s_axi_arid,
  input  logic [NUM_LANES-1:0][AXI_HBM_ADDR_W-1:0] s_axi_araddr,
  input  logic [NUM_LANES-1:0][7:0]                s_axi_arlen,
  input  logic [NUM_LANES-1:0][2:0]                s_axi_arsize,
  input  logic [NUM_LANES-1:0][1:0]                s_axi_arburst,
  input  logic [NUM_LANES-1:0]                     s_axi_arvalid,
  output logic [NUM_LANES-1:0]                     s_axi_arready,

  output logic [NUM_LANES-1:0][AXI_HBM_ID_W-1:0]   s_axi_rid,
  output logic [NUM_LANES-1:0][AXI_HBM_DATA_W-1:0] s_axi_rdata,
  output logic [NUM_LANES-1:0][1:0]                s_axi_rresp,
  output logic [NUM_LANES-1:0]                     s_axi_rlast,
  output logic [NUM_LANES-1:0]                     s_axi_rvalid,
  input  logic [NUM_LANES-1:0]                     s_axi_rready,

  // Shared HBM_NMU AXI4 Master Interface (256-bit @ 400 MHz)
  output logic [AXI_HBM_ID_W-1:0]                  m_axi_awid,
  output logic [AXI_HBM_ADDR_W-1:0]                m_axi_awaddr,
  output logic [7:0]                               m_axi_awlen,
  output logic [2:0]                               m_axi_awsize,
  output logic [1:0]                               m_axi_awburst,
  output logic                                     m_axi_awvalid,
  input  logic                                     m_axi_awready,

  output logic [AXI_HBM_DATA_W-1:0]                m_axi_wdata,
  output logic [AXI_HBM_STRB_W-1:0]                m_axi_wstrb,
  output logic                                     m_axi_wlast,
  output logic                                     m_axi_wvalid,
  input  logic                                     m_axi_wready,

  input  logic [AXI_HBM_ID_W-1:0]                  m_axi_bid,
  input  logic [1:0]                               m_axi_bresp,
  input  logic                                     m_axi_bvalid,
  output logic                                     m_axi_bready,

  output logic [AXI_HBM_ID_W-1:0]                  m_axi_arid,
  output logic [AXI_HBM_ADDR_W-1:0]                m_axi_araddr,
  output logic [7:0]                               m_axi_arlen,
  output logic [2:0]                               m_axi_arsize,
  output logic [1:0]                               m_axi_arburst,
  output logic                                     m_axi_arvalid,
  input  logic                                     m_axi_arready,

  input  logic [AXI_HBM_ID_W-1:0]                  m_axi_rid,
  input  logic [AXI_HBM_DATA_W-1:0]                m_axi_rdata,
  input  logic [1:0]                               m_axi_rresp,
  input  logic                                     m_axi_rlast,
  input  logic                                     m_axi_rvalid,
  output logic                                     m_axi_rready
);

  localparam int unsigned LANE_W = (NUM_LANES > 1) ? $clog2(NUM_LANES) : 1;

  logic rst;
  assign rst = ~aresetn | soft_rst_i;

  // Internal pre-skid master signals
  logic [AXI_HBM_ID_W-1:0]   arb_awid;
  logic [AXI_HBM_ADDR_W-1:0] arb_awaddr;
  logic [7:0]                arb_awlen;
  logic [2:0]                arb_awsize;
  logic [1:0]                arb_awburst;
  logic                      arb_awvalid, arb_awready;

  logic [AXI_HBM_DATA_W-1:0] arb_wdata;
  logic [AXI_HBM_STRB_W-1:0] arb_wstrb;
  logic                      arb_wlast, arb_wvalid, arb_wready;

  logic [AXI_HBM_ID_W-1:0]   arb_bid;
  logic [1:0]                arb_bresp;
  logic                      arb_bvalid, arb_bready;

  logic [AXI_HBM_ID_W-1:0]   arb_arid;
  logic [AXI_HBM_ADDR_W-1:0] arb_araddr;
  logic [7:0]                arb_arlen;
  logic [2:0]                arb_arsize;
  logic [1:0]                arb_arburst;
  logic                      arb_arvalid, arb_arready;

  logic [AXI_HBM_ID_W-1:0]   arb_rid;
  logic [AXI_HBM_DATA_W-1:0] arb_rdata;
  logic [1:0]                arb_rresp;
  logic                      arb_rlast, arb_rvalid, arb_rready;

  // ---------------------------------------------------------------------------
  // Write Burst Round-Robin Arbiter (locks AW + 128 W beats together)
  // ---------------------------------------------------------------------------
  logic              wr_active_q;
  logic [LANE_W-1:0] wr_grant_q;
  logic [LANE_W-1:0] wr_rr_last_q;
  logic              wr_aw_done_q;
  logic              wr_w_done_q;

  logic              wr_req_found;
  logic [LANE_W-1:0] wr_next_grant;

  always_comb begin
    wr_req_found  = 1'b0;
    wr_next_grant = '0;
    for (int unsigned step = 1; step <= NUM_LANES; step++) begin
      int unsigned idx;
      idx = (int'(wr_rr_last_q) + step) % NUM_LANES;
      if (!wr_req_found && s_axi_awvalid[idx]) begin
        wr_req_found  = 1'b1;
        wr_next_grant = LANE_W'(idx);
      end
    end
  end

  logic wr_aw_hs_now, wr_wlast_hs_now;
  assign wr_aw_hs_now    = arb_awvalid && arb_awready;
  assign wr_wlast_hs_now = arb_wvalid  && arb_wready && arb_wlast;

  always_ff @(posedge aclk) begin
    if (rst) begin
      wr_active_q  <= 1'b0;
      wr_grant_q   <= '0;
      wr_rr_last_q <= LANE_W'(NUM_LANES - 1);
      wr_aw_done_q <= 1'b0;
      wr_w_done_q  <= 1'b0;
    end else if (!wr_active_q) begin
      if (wr_req_found) begin
        wr_active_q  <= 1'b1;
        wr_grant_q   <= wr_next_grant;
        wr_aw_done_q <= 1'b0;
        wr_w_done_q  <= 1'b0;
      end
    end else begin
      if (wr_aw_hs_now) begin
        wr_aw_done_q <= 1'b1;
      end
      if (wr_wlast_hs_now) begin
        wr_w_done_q <= 1'b1;
      end
      if ((wr_aw_done_q || wr_aw_hs_now) && (wr_w_done_q || wr_wlast_hs_now)) begin
        wr_active_q  <= 1'b0;
        wr_rr_last_q <= wr_grant_q;
      end
    end
  end

  assign arb_awid    = AXI_HBM_ID_W'(wr_grant_q);
  assign arb_awaddr  = s_axi_awaddr[wr_grant_q];
  assign arb_awlen   = s_axi_awlen[wr_grant_q];
  assign arb_awsize  = s_axi_awsize[wr_grant_q];
  assign arb_awburst = s_axi_awburst[wr_grant_q];
  assign arb_awvalid = wr_active_q && (!wr_aw_done_q) && s_axi_awvalid[wr_grant_q];

  assign arb_wdata   = s_axi_wdata[wr_grant_q];
  assign arb_wstrb   = s_axi_wstrb[wr_grant_q];
  assign arb_wlast   = s_axi_wlast[wr_grant_q];
  assign arb_wvalid  = wr_active_q && (!wr_w_done_q) && s_axi_wvalid[wr_grant_q];

  always_comb begin
    s_axi_awready = '0;
    s_axi_wready  = '0;
    if (wr_active_q) begin
      if (!wr_aw_done_q) s_axi_awready[wr_grant_q] = arb_awready;
      if (!wr_w_done_q)  s_axi_wready[wr_grant_q]  = arb_wready;
    end
  end

  // B-channel demux by BID
  logic [LANE_W-1:0] b_lane_sel;
  assign b_lane_sel = (NUM_LANES > 1) ? arb_bid[LANE_W-1:0] : 1'b0;

  always_comb begin
    s_axi_bvalid = '0;
    for (int unsigned l = 0; l < NUM_LANES; l++) begin
      s_axi_bid[l]   = arb_bid;
      s_axi_bresp[l] = arb_bresp;
    end
    if (int'(b_lane_sel) < NUM_LANES) begin
      s_axi_bvalid[b_lane_sel] = arb_bvalid;
      arb_bready               = s_axi_bready[b_lane_sel];
    end else begin
      arb_bready = 1'b1;
    end
  end

  // ---------------------------------------------------------------------------
  // Read Burst Round-Robin Arbiter (AR issued with ARID = lane_id, R by RID)
  // ---------------------------------------------------------------------------
  logic              rd_active_q;
  logic [LANE_W-1:0] rd_grant_q;
  logic [LANE_W-1:0] rd_rr_last_q;

  logic              rd_req_found;
  logic [LANE_W-1:0] rd_next_grant;

  always_comb begin
    rd_req_found  = 1'b0;
    rd_next_grant = '0;
    for (int unsigned step = 1; step <= NUM_LANES; step++) begin
      int unsigned idx;
      idx = (int'(rd_rr_last_q) + step) % NUM_LANES;
      if (!rd_req_found && s_axi_arvalid[idx]) begin
        rd_req_found  = 1'b1;
        rd_next_grant = LANE_W'(idx);
      end
    end
  end

  always_ff @(posedge aclk) begin
    if (rst) begin
      rd_active_q  <= 1'b0;
      rd_grant_q   <= '0;
      rd_rr_last_q <= LANE_W'(NUM_LANES - 1);
    end else if (!rd_active_q) begin
      if (rd_req_found) begin
        rd_active_q <= 1'b1;
        rd_grant_q  <= rd_next_grant;
      end
    end else if (arb_arvalid && arb_arready) begin
      rd_active_q  <= 1'b0;
      rd_rr_last_q <= rd_grant_q;
    end
  end

  assign arb_arid    = AXI_HBM_ID_W'(rd_grant_q);
  assign arb_araddr  = s_axi_araddr[rd_grant_q];
  assign arb_arlen   = s_axi_arlen[rd_grant_q];
  assign arb_arsize  = s_axi_arsize[rd_grant_q];
  assign arb_arburst = s_axi_arburst[rd_grant_q];
  assign arb_arvalid = rd_active_q && s_axi_arvalid[rd_grant_q];

  always_comb begin
    s_axi_arready = '0;
    if (rd_active_q) begin
      s_axi_arready[rd_grant_q] = arb_arready;
    end
  end

  // R-channel demux by RID
  logic [LANE_W-1:0] r_lane_sel;
  assign r_lane_sel = (NUM_LANES > 1) ? arb_rid[LANE_W-1:0] : 1'b0;

  always_comb begin
    s_axi_rvalid = '0;
    for (int unsigned l = 0; l < NUM_LANES; l++) begin
      s_axi_rid[l]   = arb_rid;
      s_axi_rdata[l] = arb_rdata;
      s_axi_rresp[l] = arb_rresp;
      s_axi_rlast[l] = arb_rlast;
    end
    if (int'(r_lane_sel) < NUM_LANES) begin
      s_axi_rvalid[r_lane_sel] = arb_rvalid;
      arb_rready               = s_axi_rready[r_lane_sel];
    end else begin
      arb_rready = 1'b1;
    end
  end

  // ---------------------------------------------------------------------------
  // 5-Channel AXI4 Register Slices on m_axi_hbm Boundary (400 MHz Closure)
  // ---------------------------------------------------------------------------
  localparam int unsigned AW_PAY_W = AXI_HBM_ID_W + AXI_HBM_ADDR_W + 8 + 3 + 2;
  localparam int unsigned W_PAY_W  = AXI_HBM_DATA_W + AXI_HBM_STRB_W + 1;
  localparam int unsigned B_PAY_W  = AXI_HBM_ID_W + 2;
  localparam int unsigned AR_PAY_W = AXI_HBM_ID_W + AXI_HBM_ADDR_W + 8 + 3 + 2;
  localparam int unsigned R_PAY_W  = AXI_HBM_ID_W + AXI_HBM_DATA_W + 2 + 1;

  axi_skid_slice #(.DATA_W(AW_PAY_W)) u_aw_slice (
    .aclk    (aclk),
    .rst     (rst),
    .s_data  ({arb_awid, arb_awaddr, arb_awlen, arb_awsize, arb_awburst}),
    .s_valid (arb_awvalid),
    .s_ready (arb_awready),
    .m_data  ({m_axi_awid, m_axi_awaddr, m_axi_awlen, m_axi_awsize, m_axi_awburst}),
    .m_valid (m_axi_awvalid),
    .m_ready (m_axi_awready)
  );

  axi_skid_slice #(.DATA_W(W_PAY_W)) u_w_slice (
    .aclk    (aclk),
    .rst     (rst),
    .s_data  ({arb_wdata, arb_wstrb, arb_wlast}),
    .s_valid (arb_wvalid),
    .s_ready (arb_wready),
    .m_data  ({m_axi_wdata, m_axi_wstrb, m_axi_wlast}),
    .m_valid (m_axi_wvalid),
    .m_ready (m_axi_wready)
  );

  axi_skid_slice #(.DATA_W(B_PAY_W)) u_b_slice (
    .aclk    (aclk),
    .rst     (rst),
    .s_data  ({m_axi_bid, m_axi_bresp}),
    .s_valid (m_axi_bvalid),
    .s_ready (m_axi_bready),
    .m_data  ({arb_bid, arb_bresp}),
    .m_valid (arb_bvalid),
    .m_ready (arb_bready)
  );

  axi_skid_slice #(.DATA_W(AR_PAY_W)) u_ar_slice (
    .aclk    (aclk),
    .rst     (rst),
    .s_data  ({arb_arid, arb_araddr, arb_arlen, arb_arsize, arb_arburst}),
    .s_valid (arb_arvalid),
    .s_ready (arb_arready),
    .m_data  ({m_axi_arid, m_axi_araddr, m_axi_arlen, m_axi_arsize, m_axi_arburst}),
    .m_valid (m_axi_arvalid),
    .m_ready (m_axi_arready)
  );

  axi_skid_slice #(.DATA_W(R_PAY_W)) u_r_slice (
    .aclk    (aclk),
    .rst     (rst),
    .s_data  ({m_axi_rid, m_axi_rdata, m_axi_rresp, m_axi_rlast}),
    .s_valid (m_axi_rvalid),
    .s_ready (m_axi_rready),
    .m_data  ({arb_rid, arb_rdata, arb_rresp, arb_rlast}),
    .m_valid (arb_rvalid),
    .m_ready (arb_rready)
  );

  logic _unused_ok;
  assign _unused_ok = &{1'b0, s_axi_awid, s_axi_arid};

endmodule : axi_tile_arbiter
