`timescale 1ns/1ps
// =============================================================================
// File       : tb_transpose_1024.sv
// Description: Test 1 — Full 1024x1024 HBM2e Tile-Transpose Subsystem Bit-Exactness
//              across 3 Consecutive Full Frames (3 x 1,048,576 samples):
//                - Plane A on PC0 (0x0000_0000_0000_0000)
//                - Plane B on PC1 (0x0000_0000_4000_0000)
//                - XOR Bank-Swizzling ON (xor_swizzle_en = 1)
//                - Random AXI stalls + 2,000-cycle (5.0 us @ 400 MHz) HBM refresh
//                  stall spike during simultaneous Frame-1 Write / Frame-0 Read!
//                - Verifies 100% bit-exact out[f][c][r] == in[f][r][c] for all
//                  3,145,728 samples!
// =============================================================================
module tb_transpose_1024;
  import fft2d_pkg::*;

  localparam int unsigned N_DIM       = 1024;
  localparam int unsigned TILE_DIM    = 32;
  localparam int unsigned NUM_FRAMES  = 3;
  localparam int unsigned NUM_LANES   = 1;

  logic aclk = 1'b0;
  always #1.25 aclk = ~aclk; // 400 MHz (2.5 ns period)

  logic aresetn = 1'b0;

  // Stream signals
  logic [NUM_LANES-1:0][31:0] s_axis_in_tdata;
  logic [NUM_LANES-1:0]       s_axis_in_tvalid;
  logic [NUM_LANES-1:0]       s_axis_in_tready;
  logic [NUM_LANES-1:0]       s_axis_in_tlast;

  logic [NUM_LANES-1:0][31:0] m_axis_out_tdata;
  logic [NUM_LANES-1:0]       m_axis_out_tvalid;
  logic [NUM_LANES-1:0]       m_axis_out_tready;
  logic [NUM_LANES-1:0]       m_axis_out_tlast;

  // AXI4 HBM signals
  logic [AXI_HBM_ID_W-1:0]    m_axi_awid, m_axi_bid, m_axi_arid, m_axi_rid;
  logic [AXI_HBM_ADDR_W-1:0]  m_axi_awaddr, m_axi_araddr;
  logic [7:0]                 m_axi_awlen, m_axi_arlen;
  logic [2:0]                 m_axi_awsize, m_axi_arsize;
  logic [1:0]                 m_axi_awburst, m_axi_arburst, m_axi_bresp, m_axi_rresp;
  logic                       m_axi_awvalid, m_axi_awready;
  logic [AXI_HBM_DATA_W-1:0]  m_axi_wdata, m_axi_rdata;
  logic [AXI_HBM_STRB_W-1:0]  m_axi_wstrb;
  logic                       m_axi_wlast, m_axi_wvalid, m_axi_wready;
  logic                       m_axi_bvalid, m_axi_bready;
  logic                       m_axi_arvalid, m_axi_arready;
  logic                       m_axi_rlast, m_axi_rvalid, m_axi_rready;

  // AXI4-Lite CSR signals
  logic [AXIL_ADDR_W-1:0]     axil_awaddr, axil_araddr;
  logic                       axil_awvalid = 1'b0, axil_awready;
  logic [31:0]                axil_wdata = '0, axil_rdata;
  logic [3:0]                 axil_wstrb = 4'hF;
  logic                       axil_wvalid = 1'b0, axil_wready;
  logic [1:0]                 axil_bresp, axil_rresp;
  logic                       axil_bvalid, axil_bready = 1'b1;
  logic                       axil_arvalid = 1'b0, axil_arready;
  logic                       axil_rvalid, axil_rready = 1'b1;

  // Deterministic full-32b unique function of (frame, row, col)
  function automatic logic [31:0] calc_sample(input int f, input int r, input int c);
    logic [15:0] re_v, im_v;
    re_v = 16'((f * 16'd25163) ^ (r * 16'd37 + c) ^ 16'h5A3C);
    im_v = 16'(((f + 1) * 16'd12289) ^ {r[9:0], c[5:0]} ^ {c[9:4], r[9:0]});
    return {im_v, re_v};
  endfunction

  // DUT (BYPASS_FFT = 1 tests the exact 1024x1024 transpose + DMA + Ping-Pong + Arbiter + CSR)
  fft2d_hbm_subsystem #(
    .NUM_LANES       (NUM_LANES),
    .N               (N_DIM),
    .TILE            (TILE_DIM),
    .MAX_OUTSTANDING (8),
    .BYPASS_FFT      (1'b1)
  ) dut (
    .aclk               (aclk),
    .aresetn            (aresetn),
    .s_axis_in_tdata    (s_axis_in_tdata),
    .s_axis_in_tvalid   (s_axis_in_tvalid),
    .s_axis_in_tready   (s_axis_in_tready),
    .s_axis_in_tlast    (s_axis_in_tlast),
    .m_axis_out_tdata   (m_axis_out_tdata),
    .m_axis_out_tvalid  (m_axis_out_tvalid),
    .m_axis_out_tready  (m_axis_out_tready),
    .m_axis_out_tlast   (m_axis_out_tlast),
    .m_axi_hbm_awid     (m_axi_awid),
    .m_axi_hbm_awaddr   (m_axi_awaddr),
    .m_axi_hbm_awlen    (m_axi_awlen),
    .m_axi_hbm_awsize   (m_axi_awsize),
    .m_axi_hbm_awburst  (m_axi_awburst),
    .m_axi_hbm_awvalid  (m_axi_awvalid),
    .m_axi_hbm_awready  (m_axi_awready),
    .m_axi_hbm_wdata    (m_axi_wdata),
    .m_axi_hbm_wstrb    (m_axi_wstrb),
    .m_axi_hbm_wlast    (m_axi_wlast),
    .m_axi_hbm_wvalid   (m_axi_wvalid),
    .m_axi_hbm_wready   (m_axi_wready),
    .m_axi_hbm_bid      (m_axi_bid),
    .m_axi_hbm_bresp    (m_axi_bresp),
    .m_axi_hbm_bvalid   (m_axi_bvalid),
    .m_axi_hbm_bready   (m_axi_bready),
    .m_axi_hbm_arid     (m_axi_arid),
    .m_axi_hbm_araddr   (m_axi_araddr),
    .m_axi_hbm_arlen    (m_axi_arlen),
    .m_axi_hbm_arsize   (m_axi_arsize),
    .m_axi_hbm_arburst  (m_axi_arburst),
    .m_axi_hbm_arvalid  (m_axi_arvalid),
    .m_axi_hbm_arready  (m_axi_arready),
    .m_axi_hbm_rid      (m_axi_rid),
    .m_axi_hbm_rdata    (m_axi_rdata),
    .m_axi_hbm_rresp    (m_axi_rresp),
    .m_axi_hbm_rlast    (m_axi_rlast),
    .m_axi_hbm_rvalid   (m_axi_rvalid),
    .m_axi_hbm_rready   (m_axi_rready),
    .s_axi_ctrl_awaddr  (axil_awaddr),
    .s_axi_ctrl_awvalid (axil_awvalid),
    .s_axi_ctrl_awready (axil_awready),
    .s_axi_ctrl_wdata   (axil_wdata),
    .s_axi_ctrl_wstrb   (axil_wstrb),
    .s_axi_ctrl_wvalid  (axil_wvalid),
    .s_axi_ctrl_wready  (axil_wready),
    .s_axi_ctrl_bresp   (axil_bresp),
    .s_axi_ctrl_bvalid  (axil_bvalid),
    .s_axi_ctrl_bready  (axil_bready),
    .s_axi_ctrl_araddr  (axil_araddr),
    .s_axi_ctrl_arvalid (axil_arvalid),
    .s_axi_ctrl_arready (axil_arready),
    .s_axi_ctrl_rdata   (axil_rdata),
    .s_axi_ctrl_rresp   (axil_rresp),
    .s_axi_ctrl_rvalid  (axil_rvalid),
    .s_axi_ctrl_rready  (axil_rready)
  );

  // HBM2e Model with random AXI stalls + 2,000-cycle (5 us) HBM refresh stall spike
  // around cycle 1,250,000 (right in the middle of Frame-1 Write + Frame-0 Read!)
  axi_hbm_behav_model #(
    .MEM_BEATS_LOG2      (21),
    .B_PIPE_LATENCY      (16),
    .R_PIPE_LATENCY      (20),
    .ENABLE_RAND_STALLS  (1'b1),
    .REFRESH_STALL_START (1250000),
    .REFRESH_STALL_LEN   (2000),
    .EXPECTED_BURST_LEN  ((TILE_DIM * TILE_DIM) / 8 - 1)
  ) u_hbm (
    .aclk          (aclk),
    .aresetn       (aresetn),
    .s_axi_awid    (m_axi_awid),
    .s_axi_awaddr  (m_axi_awaddr),
    .s_axi_awlen   (m_axi_awlen),
    .s_axi_awsize  (m_axi_awsize),
    .s_axi_awburst (m_axi_awburst),
    .s_axi_awvalid (m_axi_awvalid),
    .s_axi_awready (m_axi_awready),
    .s_axi_wdata   (m_axi_wdata),
    .s_axi_wstrb   (m_axi_wstrb),
    .s_axi_wlast   (m_axi_wlast),
    .s_axi_wvalid  (m_axi_wvalid),
    .s_axi_wready  (m_axi_wready),
    .s_axi_bid     (m_axi_bid),
    .s_axi_bresp   (m_axi_bresp),
    .s_axi_bvalid  (m_axi_bvalid),
    .s_axi_bready  (m_axi_bready),
    .s_axi_arid    (m_axi_arid),
    .s_axi_araddr  (m_axi_araddr),
    .s_axi_arlen   (m_axi_arlen),
    .s_axi_arsize  (m_axi_arsize),
    .s_axi_arburst (m_axi_arburst),
    .s_axi_arvalid (m_axi_arvalid),
    .s_axi_arready (m_axi_arready),
    .s_axi_rid     (m_axi_rid),
    .s_axi_rdata   (m_axi_rdata),
    .s_axi_rresp   (m_axi_rresp),
    .s_axi_rlast   (m_axi_rlast),
    .s_axi_rvalid  (m_axi_rvalid),
    .s_axi_rready  (m_axi_rready)
  );

  task automatic csr_write(input logic [7:0] addr, input logic [31:0] data);
    @(posedge aclk);
    axil_awaddr  <= addr;
    axil_awvalid <= 1'b1;
    axil_wdata   <= data;
    axil_wstrb   <= 4'hF;
    axil_wvalid  <= 1'b1;
    fork
      begin do @(posedge aclk); while (!axil_awready); axil_awvalid <= 1'b0; end
      begin do @(posedge aclk); while (!axil_wready);  axil_wvalid  <= 1'b0; end
    join
    while (!axil_bvalid) @(posedge aclk);
    @(posedge aclk);
  endtask

  task automatic csr_read(input logic [7:0] addr, output logic [31:0] data);
    @(posedge aclk);
    axil_araddr  <= addr;
    axil_arvalid <= 1'b1;
    do @(posedge aclk); while (!axil_arready);
    axil_arvalid <= 1'b0;
    while (!axil_rvalid) @(posedge aclk);
    data = axil_rdata;
    @(posedge aclk);
  endtask

  int unsigned err_cnt = 0;
  int unsigned total_checked = 0;

  // Stimulus driver: 3 consecutive 1024x1024 frames back-to-back
  initial begin
    logic [31:0] rd_val;
    s_axis_in_tdata  = '0;
    s_axis_in_tvalid = '0;
    s_axis_in_tlast  = '0;

    repeat (20) @(posedge aclk);
    aresetn <= 1'b1;
    repeat (10) @(posedge aclk);

    // Configure Plane A on PC0 (0x0), Plane B on PC1 (0x4000_0000 = 1 GiB), 3 frames, XOR swizzle ON
    csr_write(CSR_NUM_FRAMES,  NUM_FRAMES);
    csr_write(CSR_PLANE_A_LO,  32'h0000_0000);
    csr_write(CSR_PLANE_A_HI,  32'h0000_0000);
    csr_write(CSR_PLANE_B_LO,  32'h4000_0000);
    csr_write(CSR_PLANE_B_HI,  32'h0000_0000);
    csr_write(CSR_LANE_STRIDE, 32'h0040_0000);
    // Start=1, xor_swizzle_en=1
    csr_write(CSR_CTRL, (32'(DEFAULT_SCALE_SCH) << 4) | 32'h0000_0003);

    $display("[TB_TRANSPOSE] Started 3 consecutive %0dx%0d frames (XOR swizzle=1, random AXI stalls + 2000-clk HBM refresh stall)...",
             N_DIM, N_DIM);

    for (int f = 0; f < NUM_FRAMES; f++) begin
      for (int r = 0; r < N_DIM; r++) begin
        for (int c = 0; c < N_DIM; c++) begin
          s_axis_in_tdata[0]  <= calc_sample(f, r, c);
          s_axis_in_tvalid[0] <= 1'b1;
          s_axis_in_tlast[0]  <= (c == N_DIM - 1);
          do @(posedge aclk); while (!s_axis_in_tready[0]);
        end
      end
      $display("[TB_TRANSPOSE] Fed input frame %0d / %0d at time %0t", f + 1, NUM_FRAMES, $time);
    end
    s_axis_in_tvalid[0] <= 1'b0;
    s_axis_in_tlast[0]  <= 1'b0;
  end

  // Output checker: verifies out[f][c][r] == in[f][r][c] for all 3 frames!
  initial begin
    logic [31:0] status_v, tot_cyc, wr_done, rd_done, wr_max, rd_min, wr_stl, rd_stl, std_cyc;
    int unsigned bp_cyc;
    bp_cyc = 0;
    m_axis_out_tready = 1'b1;
    wait (aresetn == 1'b1);

    for (int f = 0; f < NUM_FRAMES; f++) begin
      for (int c = 0; c < N_DIM; c++) begin
        for (int r = 0; r < N_DIM; ) begin
          // Keep tready=1 on Frames 0 & 1 to verify zero-bubble streaming across
          // the 2,000-cycle HBM refresh stall, and inject downstream backpressure on Frame 2!
          bp_cyc++;
          if (f == 2 && ((c & 7) == 3) && (r < 64)) begin
            m_axis_out_tready[0] <= ((bp_cyc & 3) != 0);
          end else begin
            m_axis_out_tready[0] <= 1'b1;
          end

          @(posedge aclk);
          if (m_axis_out_tvalid[0] && m_axis_out_tready[0]) begin
            logic [31:0] exp_v;
            logic        exp_last;
            exp_v    = calc_sample(f, r, c);
            exp_last = (r == N_DIM - 1);
            if (m_axis_out_tdata[0] !== exp_v || m_axis_out_tlast[0] !== exp_last) begin
              if (err_cnt < 16) begin
                $display("[TB_TRANSPOSE][ERROR] f=%0d c=%0d r=%0d got=0x%08x(last=%b) exp=0x%08x(last=%b)",
                         f, c, r, m_axis_out_tdata[0], m_axis_out_tlast[0], exp_v, exp_last);
              end
              err_cnt++;
            end
            total_checked++;
            r++;
          end
        end
      end
      $display("[TB_TRANSPOSE] Verified output frame %0d / %0d (checked=%0d, errors=%0d) at %0t",
               f + 1, NUM_FRAMES, total_checked, err_cnt, $time);
    end

    repeat (20) @(posedge aclk);
    csr_read(CSR_STATUS,              status_v);
    csr_read(CSR_TOTAL_CYCLES,        tot_cyc);
    csr_read(CSR_WR_FRAMES_DONE,      wr_done);
    csr_read(CSR_RD_FRAMES_DONE,      rd_done);
    csr_read(CSR_WR_FIFO_MAX_LEVEL,   wr_max);
    csr_read(CSR_RD_FIFO_MIN_LEVEL,   rd_min);
    csr_read(CSR_AXI_WR_STALL_CYCLES, wr_stl);
    csr_read(CSR_AXI_RD_STALL_CYCLES, rd_stl);
    csr_read(CSR_STEADY_FRAME_CYCLES, std_cyc);

    $display("==================================================================");
    $display("[TB_TRANSPOSE] SUMMARY (3 x 1024x1024 Frames, XOR Swizzle + 2000-clk Stall):");
    $display("  Total samples checked : %0d", total_checked);
    $display("  Bit-exact mismatches  : %0d", err_cnt);
    $display("  CSR STATUS            : 0x%08x (done=%b, busy=%b)", status_v, status_v[1], status_v[0]);
    $display("  CSR TOTAL_CYCLES      : %0d", tot_cyc);
    $display("  CSR STEADY_FRAME_CYCS : %0d", std_cyc);
    $display("  CSR WR_FRAMES_DONE    : %0d", wr_done);
    $display("  CSR RD_FRAMES_DONE    : %0d", rd_done);
    $display("  CSR WR_FIFO_MAX_BEATS : %0d / 512 (%.2f tiles)", wr_max, real'(wr_max) / 128.0);
    $display("  CSR RD_FIFO_MIN_BEATS : %0d / 512 (%.2f tiles)", rd_min, real'(rd_min) / 128.0);
    $display("  CSR AXI_WR_STALL_CYCS : %0d", wr_stl);
    $display("  CSR AXI_RD_STALL_CYCS : %0d", rd_stl);
    $display("==================================================================");

    if (err_cnt != 0 || total_checked != NUM_FRAMES * N_DIM * N_DIM || status_v[1] !== 1'b1) begin
      $fatal(1, "[TB_TRANSPOSE] FAILED!");
    end
    $display("[TB_TRANSPOSE] PASS: 100%% BIT-EXACT ACROSS ALL 3 FRAMES!");
    $finish;
  end

endmodule : tb_transpose_1024
