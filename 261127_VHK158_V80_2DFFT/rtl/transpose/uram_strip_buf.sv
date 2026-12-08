`timescale 1ns/1ps
// =============================================================================
// File       : uram_strip_buf.sv
// Description: Continuous-Flow Single-Buffer Strip Transposer (Garrido 2-mode
//              alternating addressing) with 2-samples/word URAM packing.
//              Used for BOTH:
//                (1) Row-strip -> Tile buffer (INPUT_PACKED_64 = 0, 32-bit in)
//                (4) Vertical-tile -> Column reorder buffer (INPUT_PACKED_64 = 1, 64-bit in)
//              For N=1024, TILE=32:
//                32 x 1024 samples = 16,384 x 72-bit words = EXACTLY 4 URAM288.
//                READ_LATENCY_B = 2 with decoupled CLB output skid FIFO for 400 MHz.
// =============================================================================
module uram_strip_buf
  import fft2d_pkg::*;
#(
  parameter int unsigned N               = FFT2D_N_DEFAULT,
  parameter int unsigned TILE            = FFT2D_TILE_DEFAULT,
  parameter bit          INPUT_PACKED_64 = 1'b0,
  parameter int unsigned IN_W            = INPUT_PACKED_64 ? WORD64_W : SAMPLE_W
) (
  input  logic                aclk,
  input  logic                aresetn,
  input  logic                soft_rst_i,

  // Input stream (32-bit 1-sample/clk when INPUT_PACKED_64=0, 64-bit 2-sample/word when 1)
  input  logic [IN_W-1:0]     s_tdata,
  input  logic                s_tvalid,
  output logic                s_tready,

  // Output stream (32-bit 1-sample/clk, m_tlast asserted every N=TILE*TILE samples)
  output logic [SAMPLE_W-1:0] m_tdata,
  output logic                m_tvalid,
  input  logic                m_tready,
  output logic                m_tlast
);

  // ---------------------------------------------------------------------------
  // Geometry Constants
  //   Grid is (a in 0..GRID_DIM-1) x (b in 0..GRID_DIM-1) x (w in 0..WORDS_PER_CELL-1)
  //   For N=1024, TILE=32: GRID_DIM=32 (5b), WORDS_PER_CELL=16 (4b), STRIP_WORDS=16384 (14b)
  // ---------------------------------------------------------------------------
  localparam int unsigned GRID_DIM       = TILE;
  localparam int unsigned WORDS_PER_CELL = N / (2 * GRID_DIM);
  localparam int unsigned G_BITS         = $clog2(GRID_DIM);
  localparam int unsigned W_BITS         = $clog2(WORDS_PER_CELL);
  localparam int unsigned ADDR_W         = 2 * G_BITS + W_BITS;
  localparam int unsigned STRIP_WORDS    = GRID_DIM * GRID_DIM * WORDS_PER_CELL;

  // synthesis translate_off
  initial begin
    if (N != TILE * TILE) begin
      $error("uram_strip_buf requires N == TILE*TILE for 2-mode square grid swap (got N=%0d, TILE=%0d)", N, TILE);
    end
  end
  // synthesis translate_on

  logic rst;
  assign rst = ~aresetn | soft_rst_i;

  // ---------------------------------------------------------------------------
  // Input 2-Sample Packer (when INPUT_PACKED_64 == 0) or Direct 64-bit Word
  // ---------------------------------------------------------------------------
  logic [WORD64_W-1:0] wr_word_data;
  logic                wr_word_valid;
  logic                wr_word_ready;

  generate
    if (INPUT_PACKED_64) begin : gen_packed_in
      assign wr_word_data  = s_tdata;
      assign wr_word_valid = s_tvalid;
      assign s_tready      = wr_word_ready;
    end else begin : gen_sample_packer
      logic                have_even_q;
      logic [SAMPLE_W-1:0] even_sample_q;

      // On even sample, we always accept into holding register; on odd sample,
      // we require URAM write slot ready.
      assign s_tready      = (~have_even_q) | wr_word_ready;
      assign wr_word_valid = have_even_q & s_tvalid;
      assign wr_word_data  = {s_tdata, even_sample_q};

      always_ff @(posedge aclk) begin
        if (rst) begin
          have_even_q   <= 1'b0;
          even_sample_q <= '0;
        end else if (s_tvalid && s_tready) begin
          if (!have_even_q) begin
            even_sample_q <= s_tdata;
            have_even_q   <= 1'b1;
          end else begin
            have_even_q   <= 1'b0;
          end
        end
      end
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // Garrido 2-Mode Alternating Strip FSM & Address Generation
  //   - When rd_active == 0 (initial fill): writes proceed unconditionally.
  //   - When rd_active == 1 (reading strip rd_mode while writing strip ~rd_mode):
  //     wr_addr(k, ~rd_mode) == rd_addr(k, rd_mode) for all k in 0..STRIP_WORDS-1.
  //     Requiring (wr_idx_q < rd_idx_q) guarantees zero URAM RW collision and
  //     zero overwrite of unread words under arbitrary backpressure.
  // ---------------------------------------------------------------------------
  logic              wr_mode_q, rd_mode_q;
  logic              rd_active_q;
  logic [ADDR_W-1:0] wr_idx_q, rd_idx_q;

  // Output word skid FIFO signals (depth 8 x 65-bit)
  localparam int unsigned WF_DEPTH = 8;
  localparam int unsigned WF_PTR_W = $clog2(WF_DEPTH); // 3

  logic [WF_PTR_W:0] wf_count_q;
  logic [1:0]        rd_pipe_vld_q;
  logic [1:0]        rd_pipe_last_b_q;
  logic [3:0]        committed_words;

  assign committed_words = 4'(wf_count_q) + 4'(rd_pipe_vld_q[0]) + 4'(rd_pipe_vld_q[1]);

  logic can_write;
  logic can_read;
  logic do_wr;
  logic do_rd;

  assign can_write     = (!rd_active_q) || (wr_idx_q < rd_idx_q);
  assign wr_word_ready = can_write;
  assign do_wr         = wr_word_valid && can_write;

  // Keep output skid FIFO topped up; regceb=1 always so m_tready never touches URAM
  assign can_read      = rd_active_q && (committed_words < 4'd6);
  assign do_rd         = can_read;

  logic do_wr_last, do_rd_last;
  assign do_wr_last = do_wr && (wr_idx_q == ADDR_W'(STRIP_WORDS - 1));
  assign do_rd_last = do_rd && (rd_idx_q == ADDR_W'(STRIP_WORDS - 1));

  always_ff @(posedge aclk) begin
    if (rst) begin
      wr_mode_q   <= 1'b0;
      rd_mode_q   <= 1'b0;
      rd_active_q <= 1'b0;
      wr_idx_q    <= '0;
      rd_idx_q    <= '0;
    end else begin
      // Write pointer & strip transition (note: do_wr_last can only occur when !rd_active_q)
      if (do_wr) begin
        if (do_wr_last) begin
          wr_idx_q  <= '0;
          wr_mode_q <= ~wr_mode_q;
        end else begin
          wr_idx_q  <= wr_idx_q + 1'b1;
        end
      end

      // Read pointer & strip transition (do_rd_last can only occur when rd_active_q)
      if (do_rd) begin
        if (do_rd_last) begin
          rd_idx_q  <= '0;
          rd_mode_q <= ~rd_mode_q;
        end else begin
          rd_idx_q  <= rd_idx_q + 1'b1;
        end
      end

      if (do_wr_last) begin
        rd_active_q <= 1'b1;
      end else if (do_rd_last) begin
        rd_active_q <= 1'b0;
      end
    end
  end

  // Decompose wr_idx_q = {wr_a (outer), wr_b (middle), wr_w (inner)}
  logic [G_BITS-1:0] wr_a, wr_b;
  logic [W_BITS-1:0] wr_w;
  logic [ADDR_W-1:0] uram_addra;

  assign wr_w       = wr_idx_q[W_BITS-1 : 0];
  assign wr_b       = wr_idx_q[W_BITS +: G_BITS];
  assign wr_a       = wr_idx_q[W_BITS + G_BITS +: G_BITS];
  assign uram_addra = (wr_mode_q == 1'b0) ? {wr_a, wr_b, wr_w} : {wr_b, wr_a, wr_w};

  // Decompose rd_idx_q = {rd_b (outer), rd_a (middle), rd_w (inner)}
  logic [G_BITS-1:0] rd_b, rd_a;
  logic [W_BITS-1:0] rd_w;
  logic [ADDR_W-1:0] uram_addrb;
  logic              rd_is_last_in_b;

  assign rd_w            = rd_idx_q[W_BITS-1 : 0];
  assign rd_a            = rd_idx_q[W_BITS +: G_BITS];
  assign rd_b            = rd_idx_q[W_BITS + G_BITS +: G_BITS];
  assign uram_addrb      = (rd_mode_q == 1'b0) ? {rd_a, rd_b, rd_w} : {rd_b, rd_a, rd_w};
  assign rd_is_last_in_b = (rd_a == G_BITS'(GRID_DIM - 1)) && (rd_w == W_BITS'(WORDS_PER_CELL - 1));

  // ---------------------------------------------------------------------------
  // UltraRAM Array: 16,384 x 72-bit = 4 URAM288 (for N=1024, TILE=32)
  //   READ_LATENCY_B = 2 for 400 MHz timing closure
  // ---------------------------------------------------------------------------
  logic [URAM_WORD_W-1:0] uram_dina;
  logic [URAM_WORD_W-1:0] uram_doutb;

  assign uram_dina = {8'h00, wr_word_data};

  generate
    if (STRIP_WORDS >= 4096) begin : gen_uram_macro
      xpm_memory_sdpram #(
        .ADDR_WIDTH_A            (ADDR_W),
        .ADDR_WIDTH_B            (ADDR_W),
        .AUTO_SLEEP_TIME         (0),
        .BYTE_WRITE_WIDTH_A      (URAM_WORD_W),
        .CASCADE_HEIGHT          (0),
        .CLOCKING_MODE           ("common_clock"),
        .ECC_MODE                ("no_ecc"),
        .MEMORY_INIT_FILE        ("none"),
        .MEMORY_INIT_PARAM       ("0"),
        .MEMORY_OPTIMIZATION     ("false"),
        .MEMORY_PRIMITIVE        ("ultra"),
        .MEMORY_SIZE             (STRIP_WORDS * URAM_WORD_W),
        .MESSAGE_CONTROL         (0),
        .READ_DATA_WIDTH_B       (URAM_WORD_W),
        .READ_LATENCY_B          (2),
        .READ_RESET_VALUE_B      ("0"),
        .RST_MODE_A              ("SYNC"),
        .RST_MODE_B              ("SYNC"),
        .SIM_ASSERT_CHK          (0),
        .USE_EMBEDDED_CONSTRAINT (0),
        .USE_MEM_INIT            (0),
        .USE_MEM_INIT_MMI        (0),
        .WAKEUP_TIME             ("disable_sleep"),
        .WRITE_DATA_WIDTH_A      (URAM_WORD_W),
        .WRITE_MODE_B            ("read_first"),
        .WRITE_PROTECT           (1)
      ) u_uram_sdpram (
        .dbiterrb       (),
        .doutb          (uram_doutb),
        .sbiterrb       (),
        .addra          (uram_addra),
        .addrb          (uram_addrb),
        .clka           (aclk),
        .clkb           (aclk),
        .dina           (uram_dina),
        .ena            (do_wr),
        .enb            (do_rd),
        .injectdbiterra (1'b0),
        .injectsbiterra (1'b0),
        .regceb         (1'b1),
        .rstb           (rst),
        .sleep          (1'b0),
        .wea            (1'b1)
      );
    end else begin : gen_auto_ram
      xpm_memory_sdpram #(
        .ADDR_WIDTH_A            (ADDR_W),
        .ADDR_WIDTH_B            (ADDR_W),
        .AUTO_SLEEP_TIME         (0),
        .BYTE_WRITE_WIDTH_A      (URAM_WORD_W),
        .CASCADE_HEIGHT          (0),
        .CLOCKING_MODE           ("common_clock"),
        .ECC_MODE                ("no_ecc"),
        .MEMORY_INIT_FILE        ("none"),
        .MEMORY_INIT_PARAM       ("0"),
        .MEMORY_OPTIMIZATION     ("false"),
        .MEMORY_PRIMITIVE        ("auto"),
        .MEMORY_SIZE             (STRIP_WORDS * URAM_WORD_W),
        .MESSAGE_CONTROL         (0),
        .READ_DATA_WIDTH_B       (URAM_WORD_W),
        .READ_LATENCY_B          (2),
        .READ_RESET_VALUE_B      ("0"),
        .RST_MODE_A              ("SYNC"),
        .RST_MODE_B              ("SYNC"),
        .SIM_ASSERT_CHK          (0),
        .USE_EMBEDDED_CONSTRAINT (0),
        .USE_MEM_INIT            (0),
        .USE_MEM_INIT_MMI        (0),
        .WAKEUP_TIME             ("disable_sleep"),
        .WRITE_DATA_WIDTH_A      (URAM_WORD_W),
        .WRITE_MODE_B            ("read_first"),
        .WRITE_PROTECT           (1)
      ) u_uram_sdpram (
        .dbiterrb       (),
        .doutb          (uram_doutb),
        .sbiterrb       (),
        .addra          (uram_addra),
        .addrb          (uram_addrb),
        .clka           (aclk),
        .clkb           (aclk),
        .dina           (uram_dina),
        .ena            (do_wr),
        .enb            (do_rd),
        .injectdbiterra (1'b0),
        .injectsbiterra (1'b0),
        .regceb         (1'b1),
        .rstb           (rst),
        .sleep          (1'b0),
        .wea            (1'b1)
      );
    end
  endgenerate

  // Track 2-cycle URAM read latency
  always_ff @(posedge aclk) begin
    if (rst) begin
      rd_pipe_vld_q    <= 2'b00;
      rd_pipe_last_b_q <= 2'b00;
    end else begin
      rd_pipe_vld_q    <= {rd_pipe_vld_q[0], do_rd};
      rd_pipe_last_b_q <= {rd_pipe_last_b_q[0], rd_is_last_in_b};
    end
  end

  // ---------------------------------------------------------------------------
  // CLB Word Skid FIFO (8 x 65-bit) + 64->32 Sample Unpacker + Output Reg Slice
  // ---------------------------------------------------------------------------
  logic [WORD64_W:0] wf_mem [0:WF_DEPTH-1];
  logic [WF_PTR_W-1:0] wf_wptr_q, wf_rptr_q;
  logic wf_push, wf_pop;

  assign wf_push = rd_pipe_vld_q[1];

  logic                unpack_odd_q;
  logic                out_can_load;
  logic [WORD64_W:0]   wf_head;

  assign wf_head      = wf_mem[wf_rptr_q];
  assign out_can_load = (~m_tvalid) | m_tready;
  assign wf_pop       = (wf_count_q != '0) && out_can_load && unpack_odd_q;

  always_ff @(posedge aclk) begin
    if (rst) begin
      wf_wptr_q  <= '0;
      wf_rptr_q  <= '0;
      wf_count_q <= '0;
    end else begin
      if (wf_push) begin
        wf_mem[wf_wptr_q] <= {rd_pipe_last_b_q[1], uram_doutb[WORD64_W-1:0]};
        wf_wptr_q         <= wf_wptr_q + 1'b1;
      end
      if (wf_pop) begin
        wf_rptr_q <= wf_rptr_q + 1'b1;
      end
      case ({wf_push, wf_pop})
        2'b10:   wf_count_q <= wf_count_q + 1'b1;
        2'b01:   wf_count_q <= wf_count_q - 1'b1;
        default: wf_count_q <= wf_count_q;
      endcase
    end
  end

  always_ff @(posedge aclk) begin
    if (rst) begin
      unpack_odd_q <= 1'b0;
      m_tvalid     <= 1'b0;
      m_tdata      <= '0;
      m_tlast      <= 1'b0;
    end else if (out_can_load) begin
      if (wf_count_q != '0) begin
        m_tvalid <= 1'b1;
        if (!unpack_odd_q) begin
          m_tdata      <= wf_head[SAMPLE_W-1:0];
          m_tlast      <= 1'b0;
          unpack_odd_q <= 1'b1;
        end else begin
          m_tdata      <= wf_head[2*SAMPLE_W-1:SAMPLE_W];
          m_tlast      <= wf_head[WORD64_W];
          unpack_odd_q <= 1'b0;
        end
      end else begin
        m_tvalid <= 1'b0;
        m_tlast  <= 1'b0;
      end
    end
  end

endmodule : uram_strip_buf
