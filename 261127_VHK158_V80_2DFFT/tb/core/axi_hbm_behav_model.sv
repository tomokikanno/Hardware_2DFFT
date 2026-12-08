`timescale 1ns/1ps
// =============================================================================
// File       : axi_hbm_behav_model.sv
// Description: Behavioral 256-bit AXI4 HBM2e Slave Model for Vivado xsim.
//              - Maps two 32 MiB windows (PC0 @ 0x0000_0000, PC1 @ 0x4000_0000
//                or arbitrary upper bits via addr folding) into a fast flat
//                256-bit SRAM array (2M beats = 64 MiB).
//              - Enforces strict AXI4 4KiB burst assertions (LEN=127, SIZE=5,
//                BURST=INCR, 4KiB alignment, zero W-interleaving).
//              - Supports random AXI stalls + deterministic 2,000-cycle (5 us)
//                HBM refresh stall spike injection!
// =============================================================================
module axi_hbm_behav_model
  import fft2d_pkg::*;
#(
  parameter int unsigned MEM_BEATS_LOG2      = 21, // 2^21 * 32B = 64 MiB flat storage
  parameter int unsigned B_PIPE_LATENCY      = 12,
  parameter int unsigned R_PIPE_LATENCY      = 16,
  parameter bit          ENABLE_RAND_STALLS  = 1'b0,
  parameter int unsigned REFRESH_STALL_START = 0,  // 0 = disabled
  parameter int unsigned REFRESH_STALL_LEN   = 2000,
  parameter int unsigned EXPECTED_BURST_LEN  = 127
) (
  input  logic                        aclk,
  input  logic                        aresetn,

  // AXI4 Slave Interface (256-bit)
  input  logic [AXI_HBM_ID_W-1:0]     s_axi_awid,
  input  logic [AXI_HBM_ADDR_W-1:0]   s_axi_awaddr,
  input  logic [7:0]                  s_axi_awlen,
  input  logic [2:0]                  s_axi_awsize,
  input  logic [1:0]                  s_axi_awburst,
  input  logic                        s_axi_awvalid,
  output logic                        s_axi_awready,

  input  logic [AXI_HBM_DATA_W-1:0]   s_axi_wdata,
  input  logic [AXI_HBM_STRB_W-1:0]   s_axi_wstrb,
  input  logic                        s_axi_wlast,
  input  logic                        s_axi_wvalid,
  output logic                        s_axi_wready,

  output logic [AXI_HBM_ID_W-1:0]     s_axi_bid,
  output logic [1:0]                  s_axi_bresp,
  output logic                        s_axi_bvalid,
  input  logic                        s_axi_bready,

  input  logic [AXI_HBM_ID_W-1:0]     s_axi_arid,
  input  logic [AXI_HBM_ADDR_W-1:0]   s_axi_araddr,
  input  logic [7:0]                  s_axi_arlen,
  input  logic [2:0]                  s_axi_arsize,
  input  logic [1:0]                  s_axi_arburst,
  input  logic                        s_axi_arvalid,
  output logic                        s_axi_arready,

  output logic [AXI_HBM_ID_W-1:0]     s_axi_rid,
  output logic [AXI_HBM_DATA_W-1:0]   s_axi_rdata,
  output logic [1:0]                  s_axi_rresp,
  output logic                        s_axi_rlast,
  output logic                        s_axi_rvalid,
  input  logic                        s_axi_rready
);

  localparam int unsigned MEM_DEPTH = (1 << MEM_BEATS_LOG2);

  // Flat 64 MiB backing store:
  //   Maps PC selector bit (addr[30] ^ addr[34]) as MSB + 32 MiB byte offset addr[24:5]
  logic [AXI_HBM_DATA_W-1:0] mem [0:MEM_DEPTH-1];

  function automatic logic [MEM_BEATS_LOG2-1:0] addr_to_idx(input logic [AXI_HBM_ADDR_W-1:0] byte_addr);
    logic pc_sel;
    pc_sel = byte_addr[30] ^ byte_addr[34] ^ byte_addr[25];
    return {pc_sel, byte_addr[5 +: (MEM_BEATS_LOG2 - 1)]};
  endfunction

  // Global cycle counter & refresh stall window
  longint unsigned cyc_cnt_q;
  logic            in_refresh_stall;
  logic [31:0]     lfsr_q;

  assign in_refresh_stall = (REFRESH_STALL_START > 0)
                         && (cyc_cnt_q >= REFRESH_STALL_START)
                         && (cyc_cnt_q < (REFRESH_STALL_START + REFRESH_STALL_LEN));

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      cyc_cnt_q <= 64'd0;
      lfsr_q    <= 32'hACE1_2026;
    end else begin
      cyc_cnt_q <= cyc_cnt_q + 64'd1;
      lfsr_q    <= {lfsr_q[30:0], lfsr_q[31] ^ lfsr_q[21] ^ lfsr_q[1] ^ lfsr_q[0]};
    end
  end

  // ---------------------------------------------------------------------------
  // Write Path Ring Buffers (AW: 32 entries, W: 512 beats, B: 32 entries)
  // ---------------------------------------------------------------------------
  logic [AXI_HBM_ID_W-1:0]   aw_id_fifo   [0:31];
  logic [AXI_HBM_ADDR_W-1:0] aw_addr_fifo [0:31];
  logic [7:0]                aw_len_fifo  [0:31];
  logic [4:0]                aw_wptr, aw_rptr;
  logic [5:0]                aw_cnt;

  logic [AXI_HBM_DATA_W-1:0] w_data_fifo [0:511];
  logic [AXI_HBM_STRB_W-1:0] w_strb_fifo [0:511];
  logic                      w_last_fifo [0:511];
  logic [8:0]                w_wptr, w_rptr;
  logic [9:0]                w_cnt;

  logic [AXI_HBM_ID_W-1:0]   b_id_fifo  [0:31];
  longint unsigned           b_cyc_fifo [0:31];
  logic [4:0]                b_wptr, b_rptr;
  logic [5:0]                b_cnt;

  logic                      have_curr_aw;
  logic [AXI_HBM_ID_W-1:0]   curr_aw_id;
  logic [AXI_HBM_ADDR_W-1:0] curr_aw_addr;
  logic [7:0]                curr_aw_len;
  int unsigned               wr_beat_idx;

  assign s_axi_awready = aresetn && (!in_refresh_stall) && (aw_cnt < 6'd28)
                      && (!ENABLE_RAND_STALLS || (lfsr_q[2:0] != 3'b000));
  assign s_axi_wready  = aresetn && (!in_refresh_stall) && (w_cnt < 10'd480)
                      && (!ENABLE_RAND_STALLS || (lfsr_q[5:3] != 3'b000));

  logic aw_push, aw_pop;
  logic w_push,  w_pop;
  logic b_push,  b_pop;

  assign aw_push = s_axi_awvalid && s_axi_awready;
  assign aw_pop  = (!have_curr_aw) && (aw_cnt != '0);
  assign w_push  = s_axi_wvalid && s_axi_wready;
  assign w_pop   = have_curr_aw && (w_cnt != '0);
  assign b_push  = w_pop && (wr_beat_idx == int'(curr_aw_len));
  assign b_pop   = (!s_axi_bvalid || s_axi_bready) && (!in_refresh_stall)
                && (b_cnt != '0) && (cyc_cnt_q >= b_cyc_fifo[b_rptr]);

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      aw_wptr      <= '0; aw_rptr <= '0; aw_cnt <= '0;
      w_wptr       <= '0; w_rptr  <= '0; w_cnt  <= '0;
      b_wptr       <= '0; b_rptr  <= '0; b_cnt  <= '0;
      have_curr_aw <= 1'b0;
      curr_aw_id   <= '0;
      curr_aw_addr <= '0;
      curr_aw_len  <= '0;
      wr_beat_idx  <= 0;
      s_axi_bvalid <= 1'b0;
      s_axi_bid    <= '0;
      s_axi_bresp  <= AXI_RESP_OKAY;
    end else begin
      if (aw_push) begin
        if (s_axi_awlen != 8'(EXPECTED_BURST_LEN) || s_axi_awsize != AXI_SIZE_32B || s_axi_awburst != AXI_BURST_INCR) begin
          $fatal(1, "[HBM_MODEL] Invalid AW burst params: len=%0d size=%0d burst=%0d",
                 s_axi_awlen, s_axi_awsize, s_axi_awburst);
        end
        if ((s_axi_awaddr & ((EXPECTED_BURST_LEN + 1) * 32 - 1)) != 0) begin
          $fatal(1, "[HBM_MODEL] Unaligned AWADDR=0x%016x", s_axi_awaddr);
        end
        aw_id_fifo[aw_wptr]   <= s_axi_awid;
        aw_addr_fifo[aw_wptr] <= s_axi_awaddr;
        aw_len_fifo[aw_wptr]  <= s_axi_awlen;
        aw_wptr               <= aw_wptr + 1'b1;
      end
      if (aw_pop) begin
        curr_aw_id   <= aw_id_fifo[aw_rptr];
        curr_aw_addr <= aw_addr_fifo[aw_rptr];
        curr_aw_len  <= aw_len_fifo[aw_rptr];
        have_curr_aw <= 1'b1;
        wr_beat_idx  <= 0;
        aw_rptr      <= aw_rptr + 1'b1;
      end
      case ({aw_push, aw_pop})
        2'b10:   aw_cnt <= aw_cnt + 1'b1;
        2'b01:   aw_cnt <= aw_cnt - 1'b1;
        default: aw_cnt <= aw_cnt;
      endcase

      if (w_push) begin
        w_data_fifo[w_wptr] <= s_axi_wdata;
        w_strb_fifo[w_wptr] <= s_axi_wstrb;
        w_last_fifo[w_wptr] <= s_axi_wlast;
        w_wptr              <= w_wptr + 1'b1;
      end
      if (w_pop) begin
        logic [AXI_HBM_ADDR_W-1:0] beat_addr;
        logic [MEM_BEATS_LOG2-1:0] m_idx;
        beat_addr = curr_aw_addr + AXI_HBM_ADDR_W'(wr_beat_idx * 32);
        m_idx     = addr_to_idx(beat_addr);
        for (int b = 0; b < AXI_HBM_STRB_W; b++) begin
          if (w_strb_fifo[w_rptr][b]) begin
            mem[m_idx][b*8 +: 8] <= w_data_fifo[w_rptr][b*8 +: 8];
          end
        end
        w_rptr <= w_rptr + 1'b1;

        if (wr_beat_idx == int'(curr_aw_len)) begin
          if (!w_last_fifo[w_rptr]) begin
            $fatal(1, "[HBM_MODEL] Missing WLAST on final beat %0d", wr_beat_idx);
          end
          have_curr_aw <= 1'b0;
          wr_beat_idx  <= 0;
        end else begin
          if (w_last_fifo[w_rptr]) begin
            $fatal(1, "[HBM_MODEL] Premature WLAST at beat %0d", wr_beat_idx);
          end
          wr_beat_idx <= wr_beat_idx + 1;
        end
      end
      case ({w_push, w_pop})
        2'b10:   w_cnt <= w_cnt + 1'b1;
        2'b01:   w_cnt <= w_cnt - 1'b1;
        default: w_cnt <= w_cnt;
      endcase

      if (b_push) begin
        b_id_fifo[b_wptr]  <= curr_aw_id;
        b_cyc_fifo[b_wptr] <= cyc_cnt_q + B_PIPE_LATENCY;
        b_wptr             <= b_wptr + 1'b1;
      end
      if (s_axi_bvalid && s_axi_bready) begin
        s_axi_bvalid <= 1'b0;
      end
      if (b_pop) begin
        s_axi_bvalid <= 1'b1;
        s_axi_bid    <= b_id_fifo[b_rptr];
        s_axi_bresp  <= AXI_RESP_OKAY;
        b_rptr       <= b_rptr + 1'b1;
      end
      case ({b_push, b_pop})
        2'b10:   b_cnt <= b_cnt + 1'b1;
        2'b01:   b_cnt <= b_cnt - 1'b1;
        default: b_cnt <= b_cnt;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Read Path: AR Queue + Delayed R Burst Streamer
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic [AXI_HBM_ID_W-1:0]   id;
    logic [AXI_HBM_ADDR_W-1:0] addr;
    logic [7:0]                len;
    longint unsigned           ready_cyc;
  } ar_entry_t;

  ar_entry_t   ar_q [$];
  ar_entry_t   curr_ar;
  logic        have_curr_ar;
  int unsigned rd_beat_idx;

  assign s_axi_arready = aresetn && (!in_refresh_stall) && (ar_q.size() < 16)
                      && (!ENABLE_RAND_STALLS || (lfsr_q[8:6] != 3'b000));

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      ar_q.delete();
      have_curr_ar <= 1'b0;
      rd_beat_idx  <= 0;
      s_axi_rvalid <= 1'b0;
      s_axi_rid    <= '0;
      s_axi_rdata  <= '0;
      s_axi_rresp  <= AXI_RESP_OKAY;
      s_axi_rlast  <= 1'b0;
    end else begin
      if (s_axi_arvalid && s_axi_arready) begin
        if (s_axi_arlen != 8'(EXPECTED_BURST_LEN) || s_axi_arsize != AXI_SIZE_32B || s_axi_arburst != AXI_BURST_INCR) begin
          $fatal(1, "[HBM_MODEL] Invalid AR burst params: len=%0d size=%0d burst=%0d",
                 s_axi_arlen, s_axi_arsize, s_axi_arburst);
        end
        if ((s_axi_araddr & ((EXPECTED_BURST_LEN + 1) * 32 - 1)) != 0) begin
          $fatal(1, "[HBM_MODEL] Unaligned ARADDR=0x%016x", s_axi_araddr);
        end
        ar_q.push_back('{
          id:        s_axi_arid,
          addr:      s_axi_araddr,
          len:       s_axi_arlen,
          ready_cyc: cyc_cnt_q + R_PIPE_LATENCY
        });
      end

      if (!have_curr_ar && (ar_q.size() > 0) && (cyc_cnt_q >= ar_q[0].ready_cyc)) begin
        curr_ar      = ar_q.pop_front();
        have_curr_ar <= 1'b1;
        rd_beat_idx  <= 0;
      end

      if (!s_axi_rvalid || s_axi_rready) begin
        if (have_curr_ar && !in_refresh_stall && (!ENABLE_RAND_STALLS || (lfsr_q[12:10] != 3'b000))) begin
          logic [AXI_HBM_ADDR_W-1:0] beat_addr;
          beat_addr    = curr_ar.addr + AXI_HBM_ADDR_W'(rd_beat_idx * 32);
          s_axi_rvalid <= 1'b1;
          s_axi_rid    <= curr_ar.id;
          s_axi_rdata  <= mem[addr_to_idx(beat_addr)];
          s_axi_rresp  <= AXI_RESP_OKAY;
          s_axi_rlast  <= (rd_beat_idx == int'(curr_ar.len));
          if (rd_beat_idx == int'(curr_ar.len)) begin
            have_curr_ar <= 1'b0;
            rd_beat_idx  <= 0;
          end else begin
            rd_beat_idx <= rd_beat_idx + 1;
          end
        end else begin
          s_axi_rvalid <= 1'b0;
          s_axi_rlast  <= 1'b0;
        end
      end
    end
  end

endmodule : axi_hbm_behav_model
