`timescale 1ns/1ps
// =============================================================================
// File       : frame_pingpong_ctrl.sv
// Description: 2-Plane HBM Ping-Pong Frame Barrier Controller.
//              - Coordinates Plane A (e.g. PC0) and Plane B (e.g. PC1) with
//                strict per-plane RAW / WAR hazard protection:
//                  PLANE_FREE -> PLANE_WRITING -> PLANE_FULL -> PLANE_READING -> PLANE_FREE
//              - Frame 0 writes Plane A; Frame 1 writes Plane B while reading Plane A;
//                Frame 2 writes Plane A while reading Plane B, ..., plus clean
//                final-frame drain and continuous (num_frames == 0) streaming!
// =============================================================================
module frame_pingpong_ctrl
  import fft2d_pkg::*;
(
  input  logic                      aclk,
  input  logic                      aresetn,
  input  logic                      soft_rst_i,

  // Control & Configuration
  input  logic                      start_i,
  input  logic [31:0]               num_frames_i, // 0 = continuous free-run
  input  logic [AXI_HBM_ADDR_W-1:0] base_plane_a_i,
  input  logic [AXI_HBM_ADDR_W-1:0] base_plane_b_i,

  // Write Master Handshake
  output logic                      wr_frame_start_o,
  output logic [AXI_HBM_ADDR_W-1:0] wr_plane_base_o,
  input  logic                      wr_frame_busy_i,
  input  logic                      wr_frame_done_i,

  // Read Master Handshake
  output logic                      rd_frame_start_o,
  output logic [AXI_HBM_ADDR_W-1:0] rd_plane_base_o,
  input  logic                      rd_frame_busy_i,
  input  logic                      rd_frame_done_i,

  // Telemetry
  output logic [31:0]               wr_frames_done_o,
  output logic [31:0]               rd_frames_done_o
);

  typedef enum logic [1:0] {
    PLANE_FREE    = 2'd0,
    PLANE_WRITING = 2'd1,
    PLANE_FULL    = 2'd2,
    PLANE_READING = 2'd3
  } plane_state_e;

  logic rst;
  assign rst = ~aresetn | soft_rst_i;

  plane_state_e plane_state_q [0:1];
  logic         running_q;
  logic [31:0]  target_frames_q;
  logic         wr_sel_q;
  logic         rd_sel_q;
  logic [31:0]  wr_launched_q;
  logic [31:0]  rd_launched_q;
  logic [31:0]  wr_done_cnt_q;
  logic [31:0]  rd_done_cnt_q;

  logic wr_more_frames, rd_more_frames;
  assign wr_more_frames = (target_frames_q == 32'd0) || (wr_launched_q < target_frames_q);
  assign rd_more_frames = (target_frames_q == 32'd0) || (rd_launched_q < target_frames_q);

  logic do_wr_start, do_rd_start;
  assign do_wr_start = running_q && wr_more_frames && !wr_frame_busy_i && !wr_frame_start_o
                    && (plane_state_q[wr_sel_q] == PLANE_FREE);
  assign do_rd_start = running_q && rd_more_frames && !rd_frame_busy_i && !rd_frame_start_o
                    && (plane_state_q[rd_sel_q] == PLANE_FULL);

  always_ff @(posedge aclk) begin
    if (rst) begin
      plane_state_q[0] <= PLANE_FREE;
      plane_state_q[1] <= PLANE_FREE;
      running_q        <= 1'b0;
      target_frames_q  <= 32'd0;
      wr_sel_q         <= 1'b0;
      rd_sel_q         <= 1'b0;
      wr_launched_q    <= 32'd0;
      rd_launched_q    <= 32'd0;
      wr_done_cnt_q    <= 32'd0;
      rd_done_cnt_q    <= 32'd0;
      wr_frame_start_o <= 1'b0;
      wr_plane_base_o  <= '0;
      rd_frame_start_o <= 1'b0;
      rd_plane_base_o  <= '0;
    end else begin
      wr_frame_start_o <= 1'b0;
      rd_frame_start_o <= 1'b0;

      if (start_i && !running_q) begin
        plane_state_q[0] <= PLANE_FREE;
        plane_state_q[1] <= PLANE_FREE;
        running_q        <= 1'b1;
        target_frames_q  <= num_frames_i;
        wr_sel_q         <= 1'b0;
        rd_sel_q         <= 1'b0;
        wr_launched_q    <= 32'd0;
        rd_launched_q    <= 32'd0;
        wr_done_cnt_q    <= 32'd0;
        rd_done_cnt_q    <= 32'd0;
      end else if (running_q) begin
        // Launch Write frame on free plane
        if (do_wr_start) begin
          plane_state_q[wr_sel_q] <= PLANE_WRITING;
          wr_frame_start_o        <= 1'b1;
          wr_plane_base_o         <= (wr_sel_q == 1'b0) ? base_plane_a_i : base_plane_b_i;
          wr_launched_q           <= wr_launched_q + 32'd1;
        end

        // Complete Write frame (all 1024 BVALIDs received) -> mark PLANE_FULL
        if (wr_frame_done_i) begin
          plane_state_q[wr_sel_q] <= PLANE_FULL;
          wr_sel_q                <= ~wr_sel_q;
          wr_done_cnt_q           <= wr_done_cnt_q + 32'd1;
        end

        // Launch Read frame on full plane
        if (do_rd_start) begin
          plane_state_q[rd_sel_q] <= PLANE_READING;
          rd_frame_start_o        <= 1'b1;
          rd_plane_base_o         <= (rd_sel_q == 1'b0) ? base_plane_a_i : base_plane_b_i;
          rd_launched_q           <= rd_launched_q + 32'd1;
        end

        // Complete Read frame (all 1024 RLASTs received) -> mark PLANE_FREE
        if (rd_frame_done_i) begin
          plane_state_q[rd_sel_q] <= PLANE_FREE;
          rd_sel_q                <= ~rd_sel_q;
          rd_done_cnt_q           <= rd_done_cnt_q + 32'd1;
          if ((target_frames_q != 32'd0) && ((rd_done_cnt_q + 32'd1) == target_frames_q)) begin
            running_q <= 1'b0;
          end
        end
      end
    end
  end

  assign wr_frames_done_o = wr_done_cnt_q;
  assign rd_frames_done_o = rd_done_cnt_q;

endmodule : frame_pingpong_ctrl
