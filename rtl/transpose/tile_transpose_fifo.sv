`timescale 1ns/1ps
// =============================================================================
// File       : tile_transpose_fifo.sv
// Description: (2) Write FIFO + Intra-Tile Transposer (4-tile depth = 4 BRAM36).
//              - Receives tiles row-by-row (r=0..TILE-1 outer, c=0..TILE-1 inner,
//                1 sample/clk) from (1) uram_strip_buf.
//              - Implemented with 8 x xpm_memory_sdpram (MEMORY_PRIMITIVE="block",
//                each 512 x 36-bit = 1 RAMB18 = total 4 BRAM36 for TILE=32).
//              - Write bank select = r[2:0], write addr = {wr_slot[1:0], r[4:3], c[4:0]}.
//              - Reads all 8 banks simultaneously at {rd_slot[1:0], j[1:0], c[4:0]}
//                (c=0..TILE-1 outer, j=0..TILE/8-1 inner, READ_LATENCY_B=2)
//                outputting 256-bit column-major beats {row[8j+7]..row[8j]}.
// =============================================================================
module tile_transpose_fifo
  import fft2d_pkg::*;
#(
  parameter int unsigned TILE = FFT2D_TILE_DEFAULT
) (
  input  logic                      aclk,
  input  logic                      aresetn,
  input  logic                      soft_rst_i,

  // Input stream from (1) uram_strip_buf (row-major within each tile, 1 sample/clk)
  input  logic [SAMPLE_W-1:0]       s_tdata,
  input  logic                      s_tvalid,
  output logic                      s_tready,
  input  logic                      s_tlast,

  // Burst claim interface to axi_tile_wr_master
  output logic                      tile_avail_o,
  input  logic                      tile_claim_i,

  // 256-bit column-major beat stream to axi_tile_wr_master W channel
  output logic [AXI_HBM_DATA_W-1:0] m_tdata,
  output logic                      m_tvalid,
  input  logic                      m_tready,
  output logic                      m_tlast,

  // Telemetry: instantaneous beat occupancy (0 .. 4*BEATS_PER_TILE, e.g. 0..512)
  output logic [15:0]               fifo_level_beats_o
);

  localparam int unsigned NUM_BANKS      = SAMPLES_PER_BEAT; // 8
  localparam int unsigned NUM_SLOTS      = 4;
  localparam int unsigned SLOT_BITS      = 2;
  localparam int unsigned PTR_W          = SLOT_BITS + 1;    // 3
  localparam int unsigned C_BITS         = $clog2(TILE);     // 5 for TILE=32
  localparam int unsigned J_DIM          = TILE / NUM_BANKS; // 4 for TILE=32, 1 for TILE=8
  localparam int unsigned J_BITS         = (J_DIM > 1) ? $clog2(J_DIM) : 1;
  localparam int unsigned BEATS_PER_TILE = (TILE * TILE) / NUM_BANKS; // 128 for TILE=32
  localparam int unsigned BANK_DEPTH     = NUM_SLOTS * BEATS_PER_TILE; // 512 for TILE=32
  localparam int unsigned BANK_ADDR_W    = $clog2(BANK_DEPTH);         // 9 for TILE=32
  localparam int unsigned R_BITS         = $clog2(TILE);

  logic rst;
  assign rst = ~aresetn | soft_rst_i;

  // ---------------------------------------------------------------------------
  // Slot Pointers:
  //   wr_tile_ptr_q    : completed tiles written into BRAM
  //   claim_tile_ptr_q : tiles claimed by axi_tile_wr_master AW launch
  //   bram_rd_ptr_q    : tiles whose 128 BRAM reads have been issued
  //   free_tile_ptr_q  : tiles whose 128 W beats have exited m_tdata/m_tready
  // ---------------------------------------------------------------------------
  logic [PTR_W-1:0] wr_tile_ptr_q;
  logic [PTR_W-1:0] claim_tile_ptr_q;
  logic [PTR_W-1:0] bram_rd_ptr_q;
  logic [PTR_W-1:0] free_tile_ptr_q;

  logic [PTR_W-1:0] used_slots_for_wr;
  assign used_slots_for_wr = wr_tile_ptr_q - free_tile_ptr_q;

  assign s_tready     = (used_slots_for_wr < PTR_W'(NUM_SLOTS));
  assign tile_avail_o = (wr_tile_ptr_q != claim_tile_ptr_q);

  // ---------------------------------------------------------------------------
  // Write Side: r = 0..TILE-1 (outer), c = 0..TILE-1 (inner)
  // ---------------------------------------------------------------------------
  logic [R_BITS-1:0] wr_r_q;
  logic [C_BITS-1:0] wr_c_q;
  logic              do_sample_wr;
  logic              wr_tile_done;

  assign do_sample_wr = s_tvalid && s_tready;
  assign wr_tile_done = do_sample_wr && (wr_r_q == R_BITS'(TILE - 1)) && (wr_c_q == C_BITS'(TILE - 1));

  always_ff @(posedge aclk) begin
    if (rst) begin
      wr_r_q        <= '0;
      wr_c_q        <= '0;
      wr_tile_ptr_q <= '0;
    end else if (do_sample_wr) begin
      if (wr_c_q == C_BITS'(TILE - 1)) begin
        wr_c_q <= '0;
        if (wr_r_q == R_BITS'(TILE - 1)) begin
          wr_r_q        <= '0;
          wr_tile_ptr_q <= wr_tile_ptr_q + 1'b1;
        end else begin
          wr_r_q <= wr_r_q + 1'b1;
        end
      end else begin
        wr_c_q <= wr_c_q + 1'b1;
      end
    end
  end

  // Claim pointer tracking
  always_ff @(posedge aclk) begin
    if (rst) begin
      claim_tile_ptr_q <= '0;
    end else if (tile_claim_i && tile_avail_o) begin
      claim_tile_ptr_q <= claim_tile_ptr_q + 1'b1;
    end
  end

  logic [2:0]             wr_bank_sel;
  logic [BANK_ADDR_W-1:0] wr_bank_addr;

  assign wr_bank_sel = wr_r_q[2:0];

  generate
    if (J_DIM > 1) begin : gen_wr_addr_multi_j
      assign wr_bank_addr = {wr_tile_ptr_q[SLOT_BITS-1:0], wr_r_q[3 +: J_BITS], wr_c_q};
    end else begin : gen_wr_addr_single_j
      assign wr_bank_addr = {wr_tile_ptr_q[SLOT_BITS-1:0], wr_c_q};
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // BRAM Read Side: c = 0..TILE-1 (outer), j = 0..J_DIM-1 (inner)
  //   Decoupled into an 8-beat x 257-bit CLB skid FIFO (READ_LATENCY_B = 2)
  // ---------------------------------------------------------------------------
  localparam int unsigned SKID_DEPTH = 8;
  localparam int unsigned SKID_PTR_W = $clog2(SKID_DEPTH); // 3

  logic [SKID_PTR_W:0] skid_count_q;
  logic [1:0]          rd_pipe_vld_q;
  logic [1:0]          rd_pipe_last_q;
  logic [3:0]          skid_committed;

  assign skid_committed = 4'(skid_count_q) + 4'(rd_pipe_vld_q[0]) + 4'(rd_pipe_vld_q[1]);

  logic              can_issue_bram_rd;
  logic              do_bram_rd;
  logic [C_BITS-1:0] rd_c_q;
  logic [J_BITS-1:0] rd_j_q;
  logic              rd_beat_is_last;

  assign can_issue_bram_rd = (bram_rd_ptr_q != wr_tile_ptr_q) && (skid_committed < 4'd6);
  assign do_bram_rd        = can_issue_bram_rd;
  assign rd_beat_is_last   = (rd_c_q == C_BITS'(TILE - 1)) && (rd_j_q == J_BITS'(J_DIM - 1));

  always_ff @(posedge aclk) begin
    if (rst) begin
      rd_c_q        <= '0;
      rd_j_q        <= '0;
      bram_rd_ptr_q <= '0;
    end else if (do_bram_rd) begin
      if (rd_j_q == J_BITS'(J_DIM - 1)) begin
        rd_j_q <= '0;
        if (rd_c_q == C_BITS'(TILE - 1)) begin
          rd_c_q        <= '0;
          bram_rd_ptr_q <= bram_rd_ptr_q + 1'b1;
        end else begin
          rd_c_q <= rd_c_q + 1'b1;
        end
      end else begin
        rd_j_q <= rd_j_q + 1'b1;
      end
    end
  end

  logic [BANK_ADDR_W-1:0] rd_bank_addr;
  generate
    if (J_DIM > 1) begin : gen_rd_addr_multi_j
      assign rd_bank_addr = {bram_rd_ptr_q[SLOT_BITS-1:0], rd_j_q, rd_c_q};
    end else begin : gen_rd_addr_single_j
      assign rd_bank_addr = {bram_rd_ptr_q[SLOT_BITS-1:0], rd_c_q};
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // 8 x xpm_memory_sdpram (512 x 36-bit each = 8 RAMB18 = 4.0 BRAM36)
  // ---------------------------------------------------------------------------
  logic [BRAM18_WORD_W-1:0] bank_dout [0:NUM_BANKS-1];
  logic [AXI_HBM_DATA_W-1:0] assembled_beat;

  genvar b;
  generate
    for (b = 0; b < NUM_BANKS; b = b + 1) begin : gen_bram_banks
      logic bank_we;
      assign bank_we = do_sample_wr && (wr_bank_sel == 3'(b));

      xpm_memory_sdpram #(
        .ADDR_WIDTH_A            (BANK_ADDR_W),
        .ADDR_WIDTH_B            (BANK_ADDR_W),
        .AUTO_SLEEP_TIME         (0),
        .BYTE_WRITE_WIDTH_A      (BRAM18_WORD_W),
        .CASCADE_HEIGHT          (0),
        .CLOCKING_MODE           ("common_clock"),
        .ECC_MODE                ("no_ecc"),
        .MEMORY_INIT_FILE        ("none"),
        .MEMORY_INIT_PARAM       ("0"),
        .MEMORY_OPTIMIZATION     ("false"),
        .MEMORY_PRIMITIVE        ("block"),
        .MEMORY_SIZE             (BANK_DEPTH * BRAM18_WORD_W),
        .MESSAGE_CONTROL         (0),
        .READ_DATA_WIDTH_B       (BRAM18_WORD_W),
        .READ_LATENCY_B          (2),
        .READ_RESET_VALUE_B      ("0"),
        .RST_MODE_A              ("SYNC"),
        .RST_MODE_B              ("SYNC"),
        .SIM_ASSERT_CHK          (0),
        .USE_EMBEDDED_CONSTRAINT (0),
        .USE_MEM_INIT            (0),
        .USE_MEM_INIT_MMI        (0),
        .WAKEUP_TIME             ("disable_sleep"),
        .WRITE_DATA_WIDTH_A      (BRAM18_WORD_W),
        .WRITE_MODE_B            ("read_first"),
        .WRITE_PROTECT           (1)
      ) u_bank_ram18 (
        .dbiterrb       (),
        .doutb          (bank_dout[b]),
        .sbiterrb       (),
        .addra          (wr_bank_addr),
        .addrb          (rd_bank_addr),
        .clka           (aclk),
        .clkb           (aclk),
        .dina           ({4'h0, s_tdata}),
        .ena            (bank_we),
        .enb            (do_bram_rd),
        .injectdbiterra (1'b0),
        .injectsbiterra (1'b0),
        .regceb         (1'b1),
        .rstb           (rst),
        .sleep          (1'b0),
        .wea            (1'b1)
      );

      assign assembled_beat[b*SAMPLE_W +: SAMPLE_W] = bank_dout[b][SAMPLE_W-1:0];
    end
  endgenerate

  always_ff @(posedge aclk) begin
    if (rst) begin
      rd_pipe_vld_q  <= 2'b00;
      rd_pipe_last_q <= 2'b00;
    end else begin
      rd_pipe_vld_q  <= {rd_pipe_vld_q[0], do_bram_rd};
      rd_pipe_last_q <= {rd_pipe_last_q[0], rd_beat_is_last};
    end
  end

  // ---------------------------------------------------------------------------
  // Output Skid FIFO (8 x 257-bit) -> m_tdata / m_tvalid / m_tready / m_tlast
  // ---------------------------------------------------------------------------
  logic [AXI_HBM_DATA_W:0] skid_mem [0:SKID_DEPTH-1];
  logic [SKID_PTR_W-1:0]   skid_wptr_q, skid_rptr_q;
  logic skid_push, skid_pop;

  assign skid_push = rd_pipe_vld_q[1];
  assign m_tvalid  = (skid_count_q != '0);
  assign m_tdata   = skid_mem[skid_rptr_q][AXI_HBM_DATA_W-1:0];
  assign m_tlast   = skid_mem[skid_rptr_q][AXI_HBM_DATA_W];
  assign skid_pop  = m_tvalid && m_tready;

  always_ff @(posedge aclk) begin
    if (rst) begin
      skid_wptr_q     <= '0;
      skid_rptr_q     <= '0;
      skid_count_q    <= '0;
      free_tile_ptr_q <= '0;
    end else begin
      if (skid_push) begin
        skid_mem[skid_wptr_q] <= {rd_pipe_last_q[1], assembled_beat};
        skid_wptr_q           <= skid_wptr_q + 1'b1;
      end
      if (skid_pop) begin
        skid_rptr_q <= skid_rptr_q + 1'b1;
        if (m_tlast) begin
          free_tile_ptr_q <= free_tile_ptr_q + 1'b1;
        end
      end
      case ({skid_push, skid_pop})
        2'b10:   skid_count_q <= skid_count_q + 1'b1;
        2'b01:   skid_count_q <= skid_count_q - 1'b1;
        default: skid_count_q <= skid_count_q;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Beat-granularity occupancy counter for telemetry (0 .. 512)
  //   Increments every 8 input samples written, decrements every 256b beat popped
  // ---------------------------------------------------------------------------
  logic [2:0]  wr_sub8_cnt_q;
  logic        wr_beat_inc;
  logic [15:0] level_beats_q;

  assign wr_beat_inc = do_sample_wr && (wr_sub8_cnt_q == 3'd7);

  always_ff @(posedge aclk) begin
    if (rst) begin
      wr_sub8_cnt_q <= '0;
      level_beats_q <= '0;
    end else begin
      if (do_sample_wr) begin
        wr_sub8_cnt_q <= wr_sub8_cnt_q + 1'b1;
      end
      case ({wr_beat_inc, skid_pop})
        2'b10:   level_beats_q <= level_beats_q + 16'd1;
        2'b01:   level_beats_q <= level_beats_q - 16'd1;
        default: level_beats_q <= level_beats_q;
      endcase
    end
  end

  assign fifo_level_beats_o = level_beats_q;

endmodule : tile_transpose_fifo
