`timescale 1ns/1ps
// =============================================================================
// File       : xfft_1024_fixed_dpic.sv
// Description: Cycle-Streaming AXI4-Stream Simulation Wrapper around AMD's
//              Official xfft_v9_1 Bit-Accurate C Model (libIp_xfft_v9_1_bitacc_cmodel.so).
//              Matches xfft_1024_fixed IP ports, 100% bit-exact butterfly/twiddle
//              convergent rounding, non-realtime backpressure, and pipeline delay!
// =============================================================================
import "DPI-C" function void xfft1024_bitacc_run_dpi(
  input  int          cfg_tdata,
  input  int unsigned xn_packed [0:1023],
  output int unsigned xk_packed [0:1023]
);

module xfft_1024_fixed (
  input  logic        aclk,
  input  logic        aclken,
  input  logic        aresetn,
  input  logic [15:0] s_axis_config_tdata,
  input  logic        s_axis_config_tvalid,
  output logic        s_axis_config_tready,
  input  logic [31:0] s_axis_data_tdata,
  input  logic        s_axis_data_tvalid,
  output logic        s_axis_data_tready,
  input  logic        s_axis_data_tlast,
  output logic [31:0] m_axis_data_tdata,
  output logic        m_axis_data_tvalid,
  input  logic        m_axis_data_tready,
  output logic        m_axis_data_tlast,
  output logic        event_frame_started,
  output logic        event_tlast_unexpected,
  output logic        event_tlast_missing,
  output logic        event_status_channel_halt,
  output logic        event_data_in_channel_halt,
  output logic        event_data_out_channel_halt
);

  // Pipelined Streaming I/O 1024-pt latency (~1,150 cycles after last input sample,
  // ~2,174 cycles from first input sample; 4-frame internal queue models pipeline storage)
  localparam int unsigned PIPE_LATENCY = 1152;
  localparam int unsigned Q_FRAMES     = 8;

  logic [15:0] active_cfg_q;
  int unsigned in_buf [0:1023];
  int unsigned in_idx_q;

  int unsigned out_frames_mem [0:Q_FRAMES-1][0:1023];
  longint unsigned ready_cyc_q [0:Q_FRAMES-1];
  logic [2:0]  q_wptr, q_rptr;
  logic [3:0]  q_cnt;
  int unsigned out_idx_q;
  longint unsigned cyc_q;

  assign s_axis_config_tready = aresetn && aclken;
  assign s_axis_data_tready   = aresetn && aclken && (q_cnt < 4'd6);

  logic frame_out_ready;
  assign frame_out_ready = (q_cnt != 4'd0) && (cyc_q >= ready_cyc_q[q_rptr]);

  assign m_axis_data_tvalid = aresetn && frame_out_ready;
  assign m_axis_data_tdata  = frame_out_ready ? out_frames_mem[q_rptr][out_idx_q] : 32'd0;
  assign m_axis_data_tlast  = frame_out_ready && (out_idx_q == 1023);

  assign event_status_channel_halt   = 1'b0;
  assign event_data_in_channel_halt  = aresetn && aclken && s_axis_data_tready && !s_axis_data_tvalid;
  assign event_data_out_channel_halt = aresetn && aclken && m_axis_data_tvalid && !m_axis_data_tready;

  always_ff @(posedge aclk) begin
    if (!aresetn) begin
      active_cfg_q           <= {5'b0, 10'b10_10_10_10_10, 1'b1};
      in_idx_q               <= 0;
      q_wptr                 <= 3'd0;
      q_rptr                 <= 3'd0;
      q_cnt                  <= 4'd0;
      out_idx_q              <= 0;
      cyc_q                  <= 64'd0;
      event_frame_started    <= 1'b0;
      event_tlast_unexpected <= 1'b0;
      event_tlast_missing    <= 1'b0;
    end else if (aclken) begin
      logic do_push_frame;
      logic do_pop_frame;
      do_push_frame = 1'b0;
      do_pop_frame  = 1'b0;

      // Advance internal pipeline clock unless output stalled with full pipeline
      if (!(m_axis_data_tvalid && !m_axis_data_tready)) begin
        cyc_q <= cyc_q + 64'd1;
      end

      event_frame_started    <= 1'b0;
      event_tlast_unexpected <= 1'b0;
      event_tlast_missing    <= 1'b0;

      if (s_axis_config_tvalid && s_axis_config_tready) begin
        active_cfg_q <= s_axis_config_tdata;
      end

      if (s_axis_data_tvalid && s_axis_data_tready) begin
        if (in_idx_q == 0) begin
          event_frame_started <= 1'b1;
        end
        in_buf[in_idx_q] = s_axis_data_tdata;
        if (in_idx_q == 1023) begin
          int unsigned tmp_out [0:1023];
          if (!s_axis_data_tlast) event_tlast_missing <= 1'b1;
          xfft1024_bitacc_run_dpi(int'(active_cfg_q), in_buf, tmp_out);
          for (int k = 0; k < 1024; k++) begin
            out_frames_mem[q_wptr][k] <= tmp_out[k];
          end
          ready_cyc_q[q_wptr] <= cyc_q + PIPE_LATENCY;
          q_wptr              <= q_wptr + 3'd1;
          do_push_frame       = 1'b1;
          in_idx_q            <= 0;
        end else begin
          if (s_axis_data_tlast) event_tlast_unexpected <= 1'b1;
          in_idx_q <= in_idx_q + 1;
        end
      end

      if (m_axis_data_tvalid && m_axis_data_tready) begin
        if (out_idx_q == 1023) begin
          out_idx_q    <= 0;
          q_rptr       <= q_rptr + 3'd1;
          do_pop_frame = 1'b1;
        end else begin
          out_idx_q <= out_idx_q + 1;
        end
      end

      case ({do_push_frame, do_pop_frame})
        2'b10:   q_cnt <= q_cnt + 4'd1;
        2'b01:   q_cnt <= q_cnt - 4'd1;
        default: q_cnt <= q_cnt;
      endcase
    end
  end

endmodule : xfft_1024_fixed
