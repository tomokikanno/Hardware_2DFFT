`timescale 1ns/1ps
// =============================================================================
// File       : tb_fft2d_hbm_subsystem.sv
// Description: Test 2 — Full Multi-Frame 1024x1024 2D-FFT + HBM2e Subsystem
//              Verification with Real AMD xfft_v9_1 IP (NUM_LANES = 1 and 3 RGB
//              sharing 1 256-bit HBM port @ 400 MHz).
//              - Feeds 2 consecutive 1024x1024 frames per lane from hex files.
//              - Captures all 1024x1024 column-major output samples per lane/frame.
//              - Verifies steady-state frame interval = 1,048,576 clocks (381 fps).
// =============================================================================
module tb_fft2d_hbm_subsystem #(
  parameter int unsigned NUM_LANES  = 3,
  parameter int unsigned NUM_FRAMES = 2
);
  import fft2d_pkg::*;

  localparam int unsigned N_DIM             = 1024;
  localparam int unsigned TILE_DIM          = 32;
  localparam int unsigned SAMPLES_PER_FRAME = N_DIM * N_DIM; // 1,048,576
  // Fixed scaling schedule: 2'b10 on stages 0,1 and 2'b01 on stages 2,3,4 => /128 per 1D FFT (/16384 2D)
  localparam logic [9:0]  TEST_SCALE_SCH    = 10'b01_01_01_10_10; // 10'h15A

  logic aclk = 1'b0;
  always #1.25 aclk = ~aclk; // 400 MHz (2.500 ns)

  logic aresetn = 1'b0;

  // Multi-lane streams
  logic [NUM_LANES-1:0][31:0] s_axis_in_tdata;
  logic [NUM_LANES-1:0]       s_axis_in_tvalid;
  logic [NUM_LANES-1:0]       s_axis_in_tready;
  logic [NUM_LANES-1:0]       s_axis_in_tlast;

  logic [NUM_LANES-1:0][31:0] m_axis_out_tdata;
  logic [NUM_LANES-1:0]       m_axis_out_tvalid;
  logic [NUM_LANES-1:0]       m_axis_out_tready;
  logic [NUM_LANES-1:0]       m_axis_out_tlast;

  // Shared 256-bit AXI4 HBM port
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

  // AXI4-Lite CSR
  logic [AXIL_ADDR_W-1:0]     axil_awaddr, axil_araddr;
  logic                       axil_awvalid = 1'b0, axil_awready;
  logic [31:0]                axil_wdata = '0, axil_rdata;
  logic [3:0]                 axil_wstrb = 4'hF;
  logic                       axil_wvalid = 1'b0, axil_wready;
  logic [1:0]                 axil_bresp, axil_rresp;
  logic                       axil_bvalid, axil_bready = 1'b1;
  logic                       axil_arvalid = 1'b0, axil_arready;
  logic                       axil_rvalid, axil_rready = 1'b1;

  fft2d_hbm_subsystem #(
    .NUM_LANES       (NUM_LANES),
    .N               (N_DIM),
    .TILE            (TILE_DIM),
    .MAX_OUTSTANDING (8),
    .BYPASS_FFT      (1'b0)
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

  // Realistic HBM2e slave model (20-cycle HBM latency + 500-cycle refresh stall)
  axi_hbm_behav_model #(
    .MEM_BEATS_LOG2      (21),
    .B_PIPE_LATENCY      (16),
    .R_PIPE_LATENCY      (24),
    .ENABLE_RAND_STALLS  (1'b0),
    .REFRESH_STALL_START (1300000),
    .REFRESH_STALL_LEN   (500),
    .EXPECTED_BURST_LEN  (127)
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

  string vec_dir;
  logic  run_started = 1'b0;
  logic [NUM_LANES-1:0] lane_out_completed = '0;

  // Control initialization
  initial begin
    if (!$value$plusargs("VEC_DIR=%s", vec_dir)) begin
      vec_dir = ".";
    end
    repeat (20) @(posedge aclk);
    aresetn <= 1'b1;
    repeat (10) @(posedge aclk);

    // Plane A = PC0 (0x0), Plane B = PC1 (0x4000_0000), 4 MiB per lane stride
    csr_write(CSR_NUM_FRAMES,  NUM_FRAMES);
    csr_write(CSR_PLANE_A_LO,  32'h0000_0000);
    csr_write(CSR_PLANE_A_HI,  32'h0000_0000);
    csr_write(CSR_PLANE_B_LO,  32'h4000_0000);
    csr_write(CSR_PLANE_B_HI,  32'h0000_0000);
    csr_write(CSR_LANE_STRIDE, 32'h0040_0000);
    // Start=1, xor_swizzle_en=1, inv_fft=0, scale_sch=TEST_SCALE_SCH
    csr_write(CSR_CTRL, (32'(TEST_SCALE_SCH) << 4) | 32'h0000_0003);
    run_started = 1'b1;
    $display("[TB_FFT2D] Started NUM_LANES=%0d, NUM_FRAMES=%0d, SCALE_SCH=0x%03x",
             NUM_LANES, NUM_FRAMES, TEST_SCALE_SCH);
  end

  // Per-lane input drivers & output capturers
  for (genvar l = 0; l < NUM_LANES; l++) begin : gen_io
    logic [31:0] in_buf  [0:SAMPLES_PER_FRAME-1];
    logic [31:0] out_buf [0:SAMPLES_PER_FRAME-1];

    initial begin
      string fn;
      s_axis_in_tdata[l]  = '0;
      s_axis_in_tvalid[l] = 1'b0;
      s_axis_in_tlast[l]  = 1'b0;
      wait (run_started == 1'b1);

      for (int f = 0; f < NUM_FRAMES; f++) begin
        fn = $sformatf("%s/in_lane%0d_frame%0d.hex", vec_dir, l, f);
        $display("[TB_FFT2D] Lane %0d loading %s at %0t...", l, fn, $time);
        $readmemh(fn, in_buf);
        $display("[TB_FFT2D] Lane %0d loaded %s, feeding samples...", l, fn);
        for (int idx = 0; idx < SAMPLES_PER_FRAME; idx++) begin
          s_axis_in_tdata[l]  <= in_buf[idx];
          s_axis_in_tvalid[l] <= 1'b1;
          s_axis_in_tlast[l]  <= ((idx & (N_DIM - 1)) == (N_DIM - 1));
          do @(posedge aclk); while (!s_axis_in_tready[l]);
          if (l == 0 && (idx == 0 || idx == 1024 || idx == 32768 || idx == 262144))
            $display("[TB_FFT2D] Lane 0 reached idx=%0d at %0t", idx, $time);
        end
        $display("[TB_FFT2D] Lane %0d fed input frame %0d / %0d at %0t", l, f + 1, NUM_FRAMES, $time);
      end
      s_axis_in_tvalid[l] <= 1'b0;
      s_axis_in_tlast[l]  <= 1'b0;
    end

    initial begin
      string fn;
      int fd;
      m_axis_out_tready[l] = 1'b1;
      wait (run_started == 1'b1);

      for (int f = 0; f < NUM_FRAMES; f++) begin
        int idx;
        idx = 0;
        while (idx < SAMPLES_PER_FRAME) begin
          @(posedge aclk);
          if (m_axis_out_tvalid[l] && m_axis_out_tready[l]) begin
            out_buf[idx] = m_axis_out_tdata[l];
            if (((idx & (N_DIM - 1)) == (N_DIM - 1)) && !m_axis_out_tlast[l]) begin
              $fatal(1, "[TB_FFT2D] Missing TLAST on lane %0d frame %0d sample %0d", l, f, idx);
            end
            idx++;
          end
        end
        fn = $sformatf("%s/out_lane%0d_frame%0d.hex", vec_dir, l, f);
        fd = $fopen(fn, "w");
        for (int k = 0; k < SAMPLES_PER_FRAME; k++) begin
          $fdisplay(fd, "%08x", out_buf[k]);
        end
        $fclose(fd);
        $display("[TB_FFT2D] Lane %0d captured output frame %0d / %0d -> %s at %0t",
                 l, f + 1, NUM_FRAMES, fn, $time);
      end
      lane_out_completed[l] = 1'b1;
    end
  end

  // Final CSR Telemetry & Steady-State Interval Check
  initial begin
    logic [31:0] status_v, tot_cyc, wr_done, rd_done, wr_max, rd_min, wr_stl, rd_stl, std_cyc;
    int fd;
    string fn;

    wait (&lane_out_completed);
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
    $display("[TB_FFT2D] TELEMETRY SUMMARY (NUM_LANES=%0d, NUM_FRAMES=%0d):", NUM_LANES, NUM_FRAMES);
    $display("  CSR STATUS            : 0x%08x (done=%b, busy=%b)", status_v, status_v[1], status_v[0]);
    $display("  CSR TOTAL_CYCLES      : %0d", tot_cyc);
    $display("  CSR STEADY_FRAME_CYCS : %0d (target = 1048576 = 381.47 fps @ 400 MHz)", std_cyc);
    $display("  CSR WR_FRAMES_DONE    : %0d", wr_done);
    $display("  CSR RD_FRAMES_DONE    : %0d", rd_done);
    $display("  CSR WR_FIFO_MAX_BEATS : %0d / 512 (%.2f tiles)", wr_max, real'(wr_max) / 128.0);
    $display("  CSR RD_FIFO_MIN_BEATS : %0d / 512 (%.2f tiles)", rd_min, real'(rd_min) / 128.0);
    $display("  CSR AXI_WR_STALL_CYCS : %0d", wr_stl);
    $display("  CSR AXI_RD_STALL_CYCS : %0d", rd_stl);
    $display("==================================================================");

    fn = $sformatf("%s/telemetry.txt", vec_dir);
    fd = $fopen(fn, "w");
    $fdisplay(fd, "num_lanes=%0d", NUM_LANES);
    $fdisplay(fd, "num_frames=%0d", NUM_FRAMES);
    $fdisplay(fd, "total_cycles=%0d", tot_cyc);
    $fdisplay(fd, "steady_frame_cycles=%0d", std_cyc);
    $fdisplay(fd, "wr_fifo_max_beats=%0d", wr_max);
    $fdisplay(fd, "rd_fifo_min_beats=%0d", rd_min);
    $fdisplay(fd, "axi_wr_stall_cycles=%0d", wr_stl);
    $fdisplay(fd, "axi_rd_stall_cycles=%0d", rd_stl);
    $fclose(fd);

    if (status_v[1] !== 1'b1 || std_cyc != 32'd1048576) begin
      $fatal(1, "[TB_FFT2D] FAILED steady-state frame interval or done flag! std_cyc=%0d", std_cyc);
    end
    $display("[TB_FFT2D] RTL SIMULATION COMPLETE (STEADY_FRAME_CYCS == 1,048,576 VERIFIED)!");
    $finish;
  end

endmodule : tb_fft2d_hbm_subsystem
