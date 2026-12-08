`timescale 1ns/1ps
// =============================================================================
// File       : tile_prefetch_fifo.sv
// Description: (3) Read Prefetch FIFO (4-tile depth = 4 BRAM36).
//              - Receives 256-bit AXI RDATA beats ({row[8j+7]..row[8j]} of col c)
//                and feeds 64-bit packed 2-sample words ({row[2k+1], row[2k]})
//                into (4) uram_strip_buf.
//              - Implemented with xpm_memory_sdpram (MEMORY_PRIMITIVE="block",
//                512 x 256-bit = EXACTLY 4 RAMB36E5 = 4.0 BRAM36, READ_LATENCY_B=2)
//                plus CLB 4:1 registered unpacker.
//              - Tracks reserved + prefetched tiles so axi_tile_rd_master keeps
//                >=2 tiles prefetched without ever overflowing the 4-tile BRAM!
// =============================================================================
module tile_prefetch_fifo
  import fft2d_pkg::*;
#(
  parameter int unsigned TILE = FFT2D_TILE_DEFAULT
) (
  input  logic                      aclk,
  input  logic                      aresetn,
  input  logic                      soft_rst_i,

  // Tile reservation handshake with axi_tile_rd_master (AR issue)
  output logic                      can_reserve_tile_o,
  input  logic                      tile_reserve_i,

  // 256-bit AXI4 Read Data input from axi_tile_rd_master
  input  logic [AXI_HBM_DATA_W-1:0] s_tdata,
  input  logic                      s_tvalid,
  output logic                      s_tready,

  // 64-bit packed 2-sample output to (4) uram_strip_buf
  output logic [WORD64_W-1:0]       m_tdata,
  output logic                      m_tvalid,
  input  logic                      m_tready,

  // Telemetry: instantaneous stored 256-bit beats ready in FIFO (0 .. 512)
  output logic [15:0]               fifo_level_beats_o
);

  localparam int unsigned NUM_SLOTS      = 4;
  localparam int unsigned BEATS_PER_TILE = (TILE * TILE) / SAMPLES_PER_BEAT; // 128 for TILE=32
  localparam int unsigned FIFO_BEATS     = NUM_SLOTS * BEATS_PER_TILE;       // 512 for TILE=32
  localparam int unsigned ADDR_W         = $clog2(FIFO_BEATS);               // 9 for TILE=32
  localparam int unsigned PTR_W          = ADDR_W + 1;                       // 10

  logic rst;
  assign rst = ~aresetn | soft_rst_i;

  // ---------------------------------------------------------------------------
  // Credit / Reservation Tracking
  //   Because axi_tile_rd_master reserves BEATS_PER_TILE slots before issuing AR,
  //   incoming RDATA beats are guaranteed free BRAM slots -> s_tready is always 1!
  // ---------------------------------------------------------------------------
  logic [PTR_W:0] rsv_beats_q;
  logic [15:0]    stored_beats_q;
  logic           do_beat_wr;
  logic           cons_beat_pop;

  assign s_tready           = 1'b1;
  assign do_beat_wr         = s_tvalid && s_tready;
  assign can_reserve_tile_o = (rsv_beats_q <= (PTR_W+1)'(FIFO_BEATS - BEATS_PER_TILE));

  always_ff @(posedge aclk) begin
    if (rst) begin
      rsv_beats_q    <= '0;
      stored_beats_q <= '0;
    end else begin
      rsv_beats_q <= rsv_beats_q
                   + (tile_reserve_i ? (PTR_W+1)'(BEATS_PER_TILE) : '0)
                   - (cons_beat_pop  ? (PTR_W+1)'(1)              : '0);

      case ({do_beat_wr, cons_beat_pop})
        2'b10:   stored_beats_q <= stored_beats_q + 16'd1;
        2'b01:   stored_beats_q <= stored_beats_q - 16'd1;
        default: stored_beats_q <= stored_beats_q;
      endcase
    end
  end

  assign fifo_level_beats_o = stored_beats_q;

  // ---------------------------------------------------------------------------
  // BRAM Write & Read Pointers + 8-beat CLB Skid FIFO (READ_LATENCY_B = 2)
  // ---------------------------------------------------------------------------
  localparam int unsigned SKID_DEPTH = 8;
  localparam int unsigned SKID_PTR_W = $clog2(SKID_DEPTH); // 3

  logic [PTR_W-1:0]      wr_ptr_q, bram_rd_ptr_q;
  logic [SKID_PTR_W:0]   skid_count_q;
  logic [1:0]            rd_pipe_vld_q;
  logic [3:0]            skid_committed;
  logic                  do_bram_rd;

  assign skid_committed = 4'(skid_count_q) + 4'(rd_pipe_vld_q[0]) + 4'(rd_pipe_vld_q[1]);
  assign do_bram_rd     = (bram_rd_ptr_q != wr_ptr_q) && (skid_committed < 4'd6);

  always_ff @(posedge aclk) begin
    if (rst) begin
      wr_ptr_q       <= '0;
      bram_rd_ptr_q  <= '0;
      rd_pipe_vld_q  <= 2'b00;
    end else begin
      if (do_beat_wr) begin
        wr_ptr_q <= wr_ptr_q + 1'b1;
      end
      if (do_bram_rd) begin
        bram_rd_ptr_q <= bram_rd_ptr_q + 1'b1;
      end
      rd_pipe_vld_q <= {rd_pipe_vld_q[0], do_bram_rd};
    end
  end

  // ---------------------------------------------------------------------------
  // 512 x 256-bit Block RAM (EXACTLY 4 RAMB36E5 = 4.0 BRAM36 for TILE=32)
  // ---------------------------------------------------------------------------
  logic [AXI_HBM_DATA_W-1:0] bram_doutb;

  xpm_memory_sdpram #(
    .ADDR_WIDTH_A            (ADDR_W),
    .ADDR_WIDTH_B            (ADDR_W),
    .AUTO_SLEEP_TIME         (0),
    .BYTE_WRITE_WIDTH_A      (AXI_HBM_DATA_W),
    .CASCADE_HEIGHT          (0),
    .CLOCKING_MODE           ("common_clock"),
    .ECC_MODE                ("no_ecc"),
    .MEMORY_INIT_FILE        ("none"),
    .MEMORY_INIT_PARAM       ("0"),
    .MEMORY_OPTIMIZATION     ("false"),
    .MEMORY_PRIMITIVE        ("block"),
    .MEMORY_SIZE             (FIFO_BEATS * AXI_HBM_DATA_W),
    .MESSAGE_CONTROL         (0),
    .READ_DATA_WIDTH_B       (AXI_HBM_DATA_W),
    .READ_LATENCY_B          (2),
    .READ_RESET_VALUE_B      ("0"),
    .RST_MODE_A              ("SYNC"),
    .RST_MODE_B              ("SYNC"),
    .SIM_ASSERT_CHK          (0),
    .USE_EMBEDDED_CONSTRAINT (0),
    .USE_MEM_INIT            (0),
    .USE_MEM_INIT_MMI        (0),
    .WAKEUP_TIME             ("disable_sleep"),
    .WRITE_DATA_WIDTH_A      (AXI_HBM_DATA_W),
    .WRITE_MODE_B            ("read_first"),
    .WRITE_PROTECT           (1)
  ) u_prefetch_bram (
    .dbiterrb       (),
    .doutb          (bram_doutb),
    .sbiterrb       (),
    .addra          (wr_ptr_q[ADDR_W-1:0]),
    .addrb          (bram_rd_ptr_q[ADDR_W-1:0]),
    .clka           (aclk),
    .clkb           (aclk),
    .dina           (s_tdata),
    .ena            (do_beat_wr),
    .enb            (do_bram_rd),
    .injectdbiterra (1'b0),
    .injectsbiterra (1'b0),
    .regceb         (1'b1),
    .rstb           (rst),
    .sleep          (1'b0),
    .wea            (1'b1)
  );

  // ---------------------------------------------------------------------------
  // CLB Skid FIFO (8 x 256-bit) + 4:1 Registered Unpacker (256b -> 4 x 64b)
  // ---------------------------------------------------------------------------
  logic [AXI_HBM_DATA_W-1:0] skid_mem [0:SKID_DEPTH-1];
  logic [SKID_PTR_W-1:0]     skid_wptr_q, skid_rptr_q;
  logic                      skid_push;
  logic [1:0]                sub_word_q;
  logic                      out_can_load;
  logic [AXI_HBM_DATA_W-1:0] skid_head;

  assign skid_push     = rd_pipe_vld_q[1];
  assign skid_head     = skid_mem[skid_rptr_q];
  assign out_can_load  = (~m_tvalid) | m_tready;
  assign cons_beat_pop = (skid_count_q != '0) && out_can_load && (sub_word_q == 2'd3);

  always_ff @(posedge aclk) begin
    if (rst) begin
      skid_wptr_q  <= '0;
      skid_rptr_q  <= '0;
      skid_count_q <= '0;
    end else begin
      if (skid_push) begin
        skid_mem[skid_wptr_q] <= bram_doutb;
        skid_wptr_q           <= skid_wptr_q + 1'b1;
      end
      if (cons_beat_pop) begin
        skid_rptr_q <= skid_rptr_q + 1'b1;
      end
      case ({skid_push, cons_beat_pop})
        2'b10:   skid_count_q <= skid_count_q + 1'b1;
        2'b01:   skid_count_q <= skid_count_q - 1'b1;
        default: skid_count_q <= skid_count_q;
      endcase
    end
  end

  always_ff @(posedge aclk) begin
    if (rst) begin
      sub_word_q <= 2'd0;
      m_tvalid   <= 1'b0;
      m_tdata    <= '0;
    end else if (out_can_load) begin
      if (skid_count_q != '0) begin
        m_tvalid   <= 1'b1;
        m_tdata    <= skid_head[sub_word_q*WORD64_W +: WORD64_W];
        sub_word_q <= sub_word_q + 2'd1;
      end else begin
        m_tvalid <= 1'b0;
      end
    end
  end

endmodule : tile_prefetch_fifo
