`timescale 1ns / 1ps
`default_nettype none

// =============================================================================
// FWFT Synchronous FIFO (Distributed LUTRAM + Registered Output Stage)
// Drives dout & valid directly from flip-flops for 400 MHz Versal closure.
// =============================================================================
module hbm_bench_sync_fifo #(
    parameter int WIDTH = 64,
    parameter int DEPTH = 32
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              clr,
    input  wire              wr_en,
    input  wire  [WIDTH-1:0] din,
    output wire              full,
    input  wire              rd_en,
    output logic [WIDTH-1:0] dout,
    output logic             valid
);
    localparam int PTR_W = $clog2(DEPTH);

    (* ram_style = "distributed" *) logic [WIDTH-1:0] mem [0:DEPTH-1];
    logic [PTR_W-1:0] wr_ptr;
    logic [PTR_W-1:0] rd_ptr;
    logic [PTR_W:0]   ram_cnt;

    assign full = (ram_cnt == DEPTH[PTR_W:0]);

    wire pop_out     = valid && rd_en;
    wire push_ok     = wr_en && !full;
    wire bypass_to_q = push_ok && (ram_cnt == '0) && (!valid || pop_out);
    wire ram_push    = push_ok && !bypass_to_q;
    wire ram_pop     = (ram_cnt != '0) && (!valid || pop_out);

    always_ff @(posedge clk) begin
        if (!rst_n || clr) begin
            wr_ptr  <= '0;
            rd_ptr  <= '0;
            ram_cnt <= '0;
            valid   <= 1'b0;
            dout    <= '0;
        end else begin
            // Unconditional write on push_ok keeps LUTRAM WE 100% independent of rd_en / AXI ready!
            if (push_ok) begin
                mem[wr_ptr] <= din;
            end
            if (ram_push) begin
                wr_ptr <= wr_ptr + 1'b1;
            end

            if (bypass_to_q) begin
                dout  <= din;
                valid <= 1'b1;
            end else if (ram_pop) begin
                dout   <= mem[rd_ptr];
                rd_ptr <= rd_ptr + 1'b1;
                valid  <= 1'b1;
            end else if (pop_out) begin
                valid <= 1'b0;
            end

            case ({ram_push, ram_pop})
                2'b10:   ram_cnt <= ram_cnt + 1'b1;
                2'b01:   ram_cnt <= ram_cnt - 1'b1;
                default: ram_cnt <= ram_cnt;
            endcase
        end
    end
endmodule

// =============================================================================
// Synthesizable CSR-Programmable HBM2e Benchmark Traffic Generator (@ 400 MHz)
// =============================================================================
module hbm_bench_tg #(
    parameter int PORT_IDX       = 0,
    parameter int AXI_ADDR_WIDTH = 64,
    parameter int AXI_DATA_WIDTH = 256,
    parameter int AXI_ID_WIDTH   = 4,
    parameter logic [63:0] DEFAULT_WR_BASE = 64'h0000_0040_0000_0000,
    parameter logic [63:0] DEFAULT_RD_BASE = 64'h0000_0040_4000_0000
) (
    input  wire                        aclk,
    input  wire                        aresetn,

    // Global synchronized triggers & status
    input  wire                        sync_start_pulse,
    input  wire                        sync_soft_rst,
    output wire                        tg_busy,
    output wire                        tg_done,
    output wire                        tg_err_nonzero,

    // Simple decoded CSR bus (4 KiB per-port aperture: byte_addr[11:0])
    input  wire                        csr_wr_en,
    input  wire  [11:0]                csr_wr_addr,
    input  wire  [31:0]                csr_wr_data,
    input  wire  [3:0]                 csr_wr_strb,
    input  wire                        csr_rd_en,
    input  wire  [11:0]                csr_rd_addr,
    output logic [31:0]                csr_rd_data,

    // AXI4 Master Interface (256-bit @ 400 MHz -> Versal HBM_NMU)
    output wire  [AXI_ID_WIDTH-1:0]    m_axi_awid,
    output wire  [AXI_ADDR_WIDTH-1:0]  m_axi_awaddr,
    output wire  [7:0]                 m_axi_awlen,
    output wire  [2:0]                 m_axi_awsize,
    output wire  [1:0]                 m_axi_awburst,
    output wire                        m_axi_awlock,
    output wire  [3:0]                 m_axi_awcache,
    output wire  [2:0]                 m_axi_awprot,
    output wire  [3:0]                 m_axi_awqos,
    output wire  [3:0]                 m_axi_awregion,
    output wire                        m_axi_awvalid,
    input  wire                        m_axi_awready,

    output logic [AXI_DATA_WIDTH-1:0]  m_axi_wdata,
    output wire  [AXI_DATA_WIDTH/8-1:0]m_axi_wstrb,
    output logic                       m_axi_wlast,
    output logic                       m_axi_wvalid,
    input  wire                        m_axi_wready,

    input  wire  [AXI_ID_WIDTH-1:0]    m_axi_bid,
    input  wire  [1:0]                 m_axi_bresp,
    input  wire                        m_axi_bvalid,
    output wire                        m_axi_bready,

    output wire  [AXI_ID_WIDTH-1:0]    m_axi_arid,
    output wire  [AXI_ADDR_WIDTH-1:0]  m_axi_araddr,
    output wire  [7:0]                 m_axi_arlen,
    output wire  [2:0]                 m_axi_arsize,
    output wire  [1:0]                 m_axi_arburst,
    output wire                        m_axi_arlock,
    output wire  [3:0]                 m_axi_arcache,
    output wire  [2:0]                 m_axi_arprot,
    output wire  [3:0]                 m_axi_arqos,
    output wire  [3:0]                 m_axi_arregion,
    output wire                        m_axi_arvalid,
    input  wire                        m_axi_arready,

    input  wire  [AXI_ID_WIDTH-1:0]    m_axi_rid,
    input  wire  [AXI_DATA_WIDTH-1:0]  m_axi_rdata,
    input  wire  [1:0]                 m_axi_rresp,
    input  wire                        m_axi_rlast,
    input  wire                        m_axi_rvalid,
    output wire                        m_axi_rready
);

    // -------------------------------------------------------------------------
    // Deterministic Address-Keyed 256-bit PRBS Generator (2 LUT levels)
    // Guarantees identical expected payload regardless of traversal / transpose
    // order while maintaining full 256-bit pseudo-random toggle density.
    // -------------------------------------------------------------------------
    function automatic logic [31:0] xorshift32(input logic [31:0] v);
        logic [31:0] x1, x2;
        begin
            x1 = v  ^ (v  << 13);
            x2 = x1 ^ (x1 >> 17);
            xorshift32 = x2 ^ (x2 << 5);
        end
    endfunction

    function automatic logic [255:0] gen_prbs256(
        input logic [31:0] seed,
        input logic [63:0] burst_addr,
        input logic [7:0]  beat_idx
    );
        logic [31:0] addr_mix;
        begin
            addr_mix = burst_addr[43:12] ^ {burst_addr[23:12], beat_idx[5:0], burst_addr[11:5], beat_idx[6:0]};
            gen_prbs256[0*32 +: 32] = xorshift32((seed ^ 32'h9E37_79B9 ^ addr_mix) | 32'h0000_0001);
            gen_prbs256[1*32 +: 32] = xorshift32((seed ^ 32'h85EB_CA6B ^ addr_mix) | 32'h0000_0001);
            gen_prbs256[2*32 +: 32] = xorshift32((seed ^ 32'hC2B2_AE35 ^ addr_mix) | 32'h0000_0001);
            gen_prbs256[3*32 +: 32] = xorshift32((seed ^ 32'h27D4_EB2F ^ addr_mix) | 32'h0000_0001);
            gen_prbs256[4*32 +: 32] = xorshift32((seed ^ 32'h1656_67B1 ^ addr_mix) | 32'h0000_0001);
            gen_prbs256[5*32 +: 32] = xorshift32((seed ^ 32'hD3A2_646C ^ addr_mix) | 32'h0000_0001);
            gen_prbs256[6*32 +: 32] = xorshift32((seed ^ 32'hFD70_46C5 ^ addr_mix) | 32'h0000_0001);
            gen_prbs256[7*32 +: 32] = xorshift32((seed ^ 32'hB55A_4F09 ^ addr_mix) | 32'h0000_0001);
        end
    endfunction

    // -------------------------------------------------------------------------
    // 4 KiB AXI Boundary Alignment / Clamping Helper
    // Ensures {1'b0, addr[11:5]} + {1'b0, len[6:0]} NEVER exceeds 127.
    // -------------------------------------------------------------------------
    function automatic logic [63:0] align_4k_safe(
        input logic [63:0] raw_addr,
        input logic [7:0]  len
    );
        logic [7:0] end_beat_in_4k;
        begin
            end_beat_in_4k = {1'b0, raw_addr[11:5]} + {1'b0, len[6:0]};
            if ((len >= 8'd127) || end_beat_in_4k[7]) begin
                align_4k_safe = {raw_addr[63:12], 12'h000};
            end else begin
                align_4k_safe = {raw_addr[63:5], 5'b00000};
            end
        end
    endfunction

    // -------------------------------------------------------------------------
    // CSR Configuration Registers
    // -------------------------------------------------------------------------
    logic        csr_start_pulse;
    logic        csr_soft_rst_pulse;

    logic [31:0] reg_cfg;             // 0x08
    logic [31:0] reg_total_bursts;    // 0x0C
    logic [63:0] reg_wr_base;         // 0x10 / 0x14
    logic [63:0] reg_rd_base;         // 0x18 / 0x1C
    logic [31:0] reg_dims;            // 0x20: {ny[15:0], nx[15:0]}
    logic [31:0] reg_stride_x;        // 0x24
    logic [31:0] reg_stride_y;        // 0x28
    logic [31:0] reg_period_cycles;   // 0x2C
    logic [31:0] reg_stagger_cycles;  // 0x30
    logic [31:0] reg_prbs_seed;       // 0x34
    logic [31:0] reg_rand_mask;       // 0x38

    wire [31:0] wmask = {
        {8{csr_wr_strb[3]}},
        {8{csr_wr_strb[2]}},
        {8{csr_wr_strb[1]}},
        {8{csr_wr_strb[0]}}
    };

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            csr_start_pulse    <= 1'b0;
            csr_soft_rst_pulse <= 1'b0;
            // Default: burst_len=127 (4KiB), rw_mode=2'b11 (RW), addr_mode=0,
            // prbs_check_en=1, xor_rd_transpose=0, max_outstanding=8, lane_ofs=0
            reg_cfg            <= 32'h0008_137F;
            reg_total_bursts   <= 32'd1024;
            reg_wr_base        <= DEFAULT_WR_BASE;
            reg_rd_base        <= DEFAULT_RD_BASE;
            reg_dims           <= {16'd32, 16'd32};
            reg_stride_x       <= 32'h0000_1000;
            reg_stride_y       <= 32'h0002_0000;
            reg_period_cycles  <= 32'd0;
            reg_stagger_cycles <= 32'd0;
            reg_prbs_seed      <= 32'hACE1_0000 | PORT_IDX[31:0];
            reg_rand_mask      <= 32'h0FFF_F000;
        end else begin
            csr_start_pulse    <= 1'b0;
            csr_soft_rst_pulse <= 1'b0;
            if (csr_wr_en) begin
                case (csr_wr_addr[11:2])
                    10'h000: begin
                        if (csr_wr_strb[0] && csr_wr_data[0]) csr_start_pulse    <= 1'b1;
                        if (csr_wr_strb[0] && csr_wr_data[1]) csr_soft_rst_pulse <= 1'b1;
                    end
                    10'h002: reg_cfg            <= (reg_cfg            & ~wmask) | (csr_wr_data & wmask);
                    10'h003: reg_total_bursts   <= (reg_total_bursts   & ~wmask) | (csr_wr_data & wmask);
                    10'h004: reg_wr_base[31:0]  <= (reg_wr_base[31:0]  & ~wmask) | (csr_wr_data & wmask);
                    10'h005: reg_wr_base[63:32] <= (reg_wr_base[63:32] & ~wmask) | (csr_wr_data & wmask);
                    10'h006: reg_rd_base[31:0]  <= (reg_rd_base[31:0]  & ~wmask) | (csr_wr_data & wmask);
                    10'h007: reg_rd_base[63:32] <= (reg_rd_base[63:32] & ~wmask) | (csr_wr_data & wmask);
                    10'h008: reg_dims           <= (reg_dims           & ~wmask) | (csr_wr_data & wmask);
                    10'h009: reg_stride_x       <= (reg_stride_x       & ~wmask) | (csr_wr_data & wmask);
                    10'h00A: reg_stride_y       <= (reg_stride_y       & ~wmask) | (csr_wr_data & wmask);
                    10'h00B: reg_period_cycles  <= (reg_period_cycles  & ~wmask) | (csr_wr_data & wmask);
                    10'h00C: reg_stagger_cycles <= (reg_stagger_cycles & ~wmask) | (csr_wr_data & wmask);
                    10'h00D: reg_prbs_seed      <= (reg_prbs_seed      & ~wmask) | (csr_wr_data & wmask);
                    10'h00E: reg_rand_mask      <= (reg_rand_mask      & ~wmask) | (csr_wr_data & wmask);
                    default: ;
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // Latched Runtime Parameters & Engine State Machine
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        ST_IDLE    = 2'd0,
        ST_STAGGER = 2'd1,
        ST_ACTIVE  = 2'd2,
        ST_DONE    = 2'd3
    } tg_state_e;

    tg_state_e   state;
    logic [31:0] stagger_cnt;
    logic [31:0] ts_cycle_cnt;

    logic [7:0]  cfg_burst_len;
    logic [1:0]  cfg_rw_mode;
    logic [1:0]  cfg_addr_mode;
    logic        cfg_prbs_check_en;
    logic        cfg_xor_rd_transpose;
    logic [5:0]  cfg_max_os;
    logic [4:0]  cfg_lane_ofs;
    logic [31:0] cfg_total_bursts;
    logic [63:0] cfg_wr_base;
    logic [63:0] cfg_rd_base;
    logic [15:0] cfg_nx;
    logic [15:0] cfg_ny;
    logic [63:0] cfg_stride_x;
    logic [63:0] cfg_stride_y;
    logic [31:0] cfg_period;
    logic [31:0] cfg_stagger;
    logic [31:0] cfg_prbs_seed;
    logic [31:0] cfg_rand_mask;

    wire soft_rst_any = csr_soft_rst_pulse || sync_soft_rst;
    wire start_any    = csr_start_pulse    || sync_start_pulse;
    logic fifo_clr;

    // Schedule / completion down-counters & 6-bit inflight trackers (timing-clean @ 400 MHz)
    logic        wr_has_bursts;
    logic [31:0] wr_bursts_rem;
    logic [31:0] b_rem_cnt;
    logic        wr_b_done_q;
    logic [5:0]  cur_wr_inflight;

    logic        rd_has_bursts;
    logic [31:0] rd_bursts_rem;
    logic [31:0] r_rem_cnt;
    logic        rd_r_done_q;
    logic [5:0]  cur_rd_inflight;

    wire wr_en_cfg   = cfg_rw_mode[1];
    wire rd_en_cfg   = cfg_rw_mode[0];
    wire wr_all_done = !wr_en_cfg || wr_b_done_q;
    wire rd_all_done = !rd_en_cfg || rd_r_done_q;

    // -------------------------------------------------------------------------
    // FIFOs for Decoupled AW / W / B and AR / R / Timestamp Tracking (Depth 32)
    // -------------------------------------------------------------------------
    logic        aw_fifo_full, aw_fifo_valid, aw_fifo_push;
    logic [63:0] aw_fifo_addr, wr_sched_addr;
    wire         aw_fifo_pop = m_axi_awready;

    logic        w_fifo_full, w_fifo_valid, w_fifo_pop;
    logic [63:0] w_fifo_addr;

    logic        wr_ts_full, wr_ts_valid;
    logic [31:0] wr_ts_dout;
    wire         wr_ts_push = m_axi_awvalid && m_axi_awready;
    wire         wr_ts_pop  = m_axi_bvalid  && m_axi_bready;

    logic        ar_fifo_full, ar_fifo_valid, ar_fifo_push;
    logic [63:0] ar_fifo_addr, rd_sched_addr;
    wire         ar_fifo_pop = m_axi_arready;

    logic        r_exp_full, r_exp_valid;
    logic [63:0] r_exp_addr;
    wire         r_exp_pop = m_axi_rvalid && m_axi_rready && m_axi_rlast;

    logic        rd_ts_full, rd_ts_valid;
    logic [31:0] rd_ts_dout;
    wire         rd_ts_push = m_axi_arvalid && m_axi_arready;
    wire         rd_ts_pop  = r_exp_pop;

    hbm_bench_sync_fifo #(.WIDTH(64), .DEPTH(32)) u_aw_req_fifo (
        .clk   (aclk),
        .rst_n (aresetn),
        .clr   (fifo_clr),
        .wr_en (aw_fifo_push),
        .din   (wr_sched_addr),
        .full  (aw_fifo_full),
        .rd_en (aw_fifo_pop),
        .dout  (aw_fifo_addr),
        .valid (aw_fifo_valid)
    );

    hbm_bench_sync_fifo #(.WIDTH(64), .DEPTH(32)) u_w_req_fifo (
        .clk   (aclk),
        .rst_n (aresetn),
        .clr   (fifo_clr),
        .wr_en (aw_fifo_push),
        .din   (wr_sched_addr),
        .full  (w_fifo_full),
        .rd_en (w_fifo_pop),
        .dout  (w_fifo_addr),
        .valid (w_fifo_valid)
    );

    hbm_bench_sync_fifo #(.WIDTH(32), .DEPTH(32)) u_wr_ts_fifo (
        .clk   (aclk),
        .rst_n (aresetn),
        .clr   (fifo_clr),
        .wr_en (wr_ts_push),
        .din   (ts_cycle_cnt),
        .full  (wr_ts_full),
        .rd_en (wr_ts_pop),
        .dout  (wr_ts_dout),
        .valid (wr_ts_valid)
    );

    hbm_bench_sync_fifo #(.WIDTH(64), .DEPTH(32)) u_ar_req_fifo (
        .clk   (aclk),
        .rst_n (aresetn),
        .clr   (fifo_clr),
        .wr_en (ar_fifo_push),
        .din   (rd_sched_addr),
        .full  (ar_fifo_full),
        .rd_en (ar_fifo_pop),
        .dout  (ar_fifo_addr),
        .valid (ar_fifo_valid)
    );

    hbm_bench_sync_fifo #(.WIDTH(64), .DEPTH(32)) u_r_exp_fifo (
        .clk   (aclk),
        .rst_n (aresetn),
        .clr   (fifo_clr),
        .wr_en (ar_fifo_push),
        .din   (rd_sched_addr),
        .full  (r_exp_full),
        .rd_en (r_exp_pop),
        .dout  (r_exp_addr),
        .valid (r_exp_valid)
    );

    hbm_bench_sync_fifo #(.WIDTH(32), .DEPTH(32)) u_rd_ts_fifo (
        .clk   (aclk),
        .rst_n (aresetn),
        .clr   (fifo_clr),
        .wr_en (rd_ts_push),
        .din   (ts_cycle_cnt),
        .full  (rd_ts_full),
        .rd_en (rd_ts_pop),
        .dout  (rd_ts_dout),
        .valid (rd_ts_valid)
    );

    // -------------------------------------------------------------------------
    // AXI4 Constant & Registered Channel Assignments
    // -------------------------------------------------------------------------
    assign m_axi_awid     = '0;
    assign m_axi_awaddr   = aw_fifo_addr[AXI_ADDR_WIDTH-1:0];
    assign m_axi_awlen    = cfg_burst_len;
    assign m_axi_awsize   = 3'd5;    // 32 bytes / beat (256-bit)
    assign m_axi_awburst  = 2'b01;   // INCR
    assign m_axi_awlock   = 1'b0;
    assign m_axi_awcache  = 4'b0011; // Normal Non-cacheable Bufferable
    assign m_axi_awprot   = 3'b000;
    assign m_axi_awqos    = 4'h0;
    assign m_axi_awregion = 4'h0;
    assign m_axi_awvalid  = (state == ST_ACTIVE) && aw_fifo_valid;

    assign m_axi_wstrb    = {(AXI_DATA_WIDTH/8){1'b1}};
    assign m_axi_bready   = (state == ST_ACTIVE) && wr_ts_valid;

    assign m_axi_arid     = '0;
    assign m_axi_araddr   = ar_fifo_addr[AXI_ADDR_WIDTH-1:0];
    assign m_axi_arlen    = cfg_burst_len;
    assign m_axi_arsize   = 3'd5;    // 32 bytes / beat (256-bit)
    assign m_axi_arburst  = 2'b01;   // INCR
    assign m_axi_arlock   = 1'b0;
    assign m_axi_arcache  = 4'b0011;
    assign m_axi_arprot   = 3'b000;
    assign m_axi_arqos    = 4'h0;
    assign m_axi_arregion = 4'h0;
    assign m_axi_arvalid  = (state == ST_ACTIVE) && ar_fifo_valid;

    assign m_axi_rready   = (state == ST_ACTIVE) && rd_ts_valid && r_exp_valid;

    // -------------------------------------------------------------------------
    // Write & Read Address Iteration + Rate Pacers (Down-Counter 400 MHz Arch)
    // -------------------------------------------------------------------------
    logic [15:0] wr_x, wr_y;
    logic [15:0] wr_x_rem, wr_y_rem;
    logic [63:0] wr_row_addr, wr_cur_addr;
    logic [31:0] wr_lfsr;
    logic [31:0] wr_period_rem, wr_credits_rem;
    logic [15:0] wr_pace_credits;
    logic        wr_credit_add_q;
    logic        wr_credits_avail_q;
    logic        wr_period_zero_cfg;

    logic [15:0] rd_x, rd_y;
    logic [15:0] rd_x_rem, rd_y_rem;
    logic [63:0] rd_row_addr, rd_cur_addr;
    logic [31:0] rd_lfsr;
    logic [31:0] rd_period_rem, rd_credits_rem;
    logic [15:0] rd_pace_credits;
    logic        rd_credit_add_q;
    logic        rd_credits_avail_q;
    logic        rd_period_zero_cfg;

    wire wr_pace_ok = wr_period_zero_cfg || (wr_pace_credits != 16'd0);
    wire rd_pace_ok = rd_period_zero_cfg || (rd_pace_credits != 16'd0);

    assign aw_fifo_push = (state == ST_ACTIVE) &&
                          wr_en_cfg &&
                          wr_has_bursts &&
                          (cur_wr_inflight < cfg_max_os) &&
                          wr_pace_ok &&
                          !aw_fifo_full &&
                          !w_fifo_full;

    assign ar_fifo_push = (state == ST_ACTIVE) &&
                          rd_en_cfg &&
                          rd_has_bursts &&
                          (cur_rd_inflight < cfg_max_os) &&
                          rd_pace_ok &&
                          !ar_fifo_full &&
                          !r_exp_full;

    // Combinational burst address selection (registered inside FWFT FIFOs)
    always_comb begin
        logic [63:0] wr_raw;
        logic [63:0] rd_raw;
        logic [4:0]  wx5, wy5, rx5, ry5;

        wx5 = wr_x[4:0];
        wy5 = wr_y[4:0];
        if (cfg_xor_rd_transpose) begin
            // Column-FFT transposed order: inner wr_x_like counter sweeps y=0..31, outer sweeps x=0..31
            ry5 = rd_x[4:0];
            rx5 = rd_y[4:0];
        end else begin
            rx5 = rd_x[4:0];
            ry5 = rd_y[4:0];
        end

        case (cfg_addr_mode)
            2'd0:    wr_raw = wr_cur_addr;
            2'd1:    wr_raw = {cfg_wr_base[63:12], 12'h000} +
                              {42'd0, wx5, (wy5 ^ wx5 ^ cfg_lane_ofs), 12'h000};
            default: wr_raw = {cfg_wr_base[63:12], 12'h000} +
                              {32'd0, (wr_lfsr & cfg_rand_mask)};
        endcase

        case (cfg_addr_mode)
            2'd0:    rd_raw = rd_cur_addr;
            2'd1:    rd_raw = {cfg_rd_base[63:12], 12'h000} +
                              {42'd0, rx5, (ry5 ^ rx5 ^ cfg_lane_ofs), 12'h000};
            default: rd_raw = {cfg_rd_base[63:12], 12'h000} +
                              {32'd0, (rd_lfsr & cfg_rand_mask)};
        endcase

        wr_sched_addr = align_4k_safe(wr_raw, cfg_burst_len);
        rd_sched_addr = align_4k_safe(rd_raw, cfg_burst_len);
    end

    // Latch helper values for clean start transition
    wire [7:0]  init_burst_len = (reg_cfg[7:0] > 8'd127) ? 8'd127 : reg_cfg[7:0];
    wire [5:0]  init_max_os    = (reg_cfg[21:16] == 6'd0) ? 6'd1 :
                                 (reg_cfg[21:16] > 6'd32) ? 6'd32 : reg_cfg[21:16];
    wire [15:0] init_nx        = (reg_dims[15:0]  == 16'd0) ? 16'd1 : reg_dims[15:0];
    wire [15:0] init_ny        = (reg_dims[31:16] == 16'd0) ? 16'd1 : reg_dims[31:16];

    always_ff @(posedge aclk) begin
        if (!aresetn || soft_rst_any) begin
            state                <= ST_IDLE;
            fifo_clr             <= 1'b1;
            stagger_cnt          <= 32'd0;
            ts_cycle_cnt         <= 32'd0;
            cfg_burst_len        <= 8'd127;
            cfg_rw_mode          <= 2'b11;
            cfg_addr_mode        <= 2'd0;
            cfg_prbs_check_en    <= 1'b1;
            cfg_xor_rd_transpose <= 1'b0;
            cfg_max_os           <= 6'd8;
            cfg_lane_ofs         <= 5'd0;
            cfg_total_bursts     <= 32'd0;
            cfg_wr_base          <= DEFAULT_WR_BASE;
            cfg_rd_base          <= DEFAULT_RD_BASE;
            cfg_nx               <= 16'd32;
            cfg_ny               <= 16'd32;
            cfg_stride_x         <= 64'h1000;
            cfg_stride_y         <= 64'h20000;
            cfg_period           <= 32'd0;
            cfg_stagger          <= 32'd0;
            cfg_prbs_seed        <= 32'hACE1_0000;
            cfg_rand_mask        <= 32'h0FFF_F000;
            wr_has_bursts        <= 1'b0;
            wr_bursts_rem        <= 32'd0;
            b_rem_cnt            <= 32'd0;
            wr_b_done_q          <= 1'b1;
            cur_wr_inflight      <= 6'd0;
            rd_has_bursts        <= 1'b0;
            rd_bursts_rem        <= 32'd0;
            r_rem_cnt            <= 32'd0;
            rd_r_done_q          <= 1'b1;
            cur_rd_inflight      <= 6'd0;
            wr_x                 <= 16'd0;
            wr_y                 <= 16'd0;
            wr_x_rem             <= 16'd0;
            wr_y_rem             <= 16'd0;
            wr_row_addr          <= 64'd0;
            wr_cur_addr          <= 64'd0;
            wr_lfsr              <= 32'h1357_9BDF;
            wr_period_rem        <= 32'd0;
            wr_pace_credits      <= 16'd0;
            wr_credits_rem       <= 32'd0;
            wr_credit_add_q      <= 1'b0;
            wr_credits_avail_q   <= 1'b0;
            wr_period_zero_cfg   <= 1'b1;
            rd_x                 <= 16'd0;
            rd_y                 <= 16'd0;
            rd_x_rem             <= 16'd0;
            rd_y_rem             <= 16'd0;
            rd_row_addr          <= 64'd0;
            rd_cur_addr          <= 64'd0;
            rd_lfsr              <= 32'h1357_9BDF;
            rd_period_rem        <= 32'd0;
            rd_pace_credits      <= 16'd0;
            rd_credits_rem       <= 32'd0;
            rd_credit_add_q      <= 1'b0;
            rd_credits_avail_q   <= 1'b0;
            rd_period_zero_cfg   <= 1'b1;
        end else begin
            fifo_clr <= 1'b0;

            case (state)
                ST_IDLE, ST_DONE: begin
                    if (start_any) begin
                        logic [15:0] eff_nx, eff_ny;
                        eff_nx = (reg_cfg[11:10] == 2'd1) ? 16'd32 : init_nx;
                        eff_ny = (reg_cfg[11:10] == 2'd1) ? 16'd32 : init_ny;

                        cfg_burst_len        <= init_burst_len;
                        cfg_rw_mode          <= reg_cfg[9:8];
                        cfg_addr_mode        <= reg_cfg[11:10];
                        cfg_prbs_check_en    <= reg_cfg[12];
                        cfg_xor_rd_transpose <= reg_cfg[13];
                        cfg_max_os           <= init_max_os;
                        cfg_lane_ofs         <= reg_cfg[28:24];
                        cfg_total_bursts     <= reg_total_bursts;
                        cfg_wr_base          <= {reg_wr_base[63:5], 5'b0};
                        cfg_rd_base          <= {reg_rd_base[63:5], 5'b0};
                        cfg_nx               <= eff_nx;
                        cfg_ny               <= eff_ny;
                        cfg_stride_x         <= {32'd0, reg_stride_x[31:5], 5'b0};
                        cfg_stride_y         <= {32'd0, reg_stride_y[31:5], 5'b0};
                        cfg_period           <= reg_period_cycles - 32'd1;
                        cfg_stagger          <= reg_stagger_cycles;
                        cfg_prbs_seed        <= reg_prbs_seed;
                        cfg_rand_mask        <= {reg_rand_mask[31:12], 12'h000};

                        wr_has_bursts        <= (reg_total_bursts != 32'd0) && reg_cfg[9];
                        wr_bursts_rem        <= reg_total_bursts;
                        b_rem_cnt            <= reg_total_bursts;
                        wr_b_done_q          <= !reg_cfg[9] || (reg_total_bursts == 32'd0);
                        cur_wr_inflight      <= 6'd0;

                        rd_has_bursts        <= (reg_total_bursts != 32'd0) && reg_cfg[8];
                        rd_bursts_rem        <= reg_total_bursts;
                        r_rem_cnt            <= reg_total_bursts;
                        rd_r_done_q          <= !reg_cfg[8] || (reg_total_bursts == 32'd0);
                        cur_rd_inflight      <= 6'd0;

                        wr_x                 <= 16'd0;
                        wr_y                 <= 16'd0;
                        wr_x_rem             <= eff_nx - 16'd1;
                        wr_y_rem             <= eff_ny - 16'd1;
                        wr_row_addr          <= {reg_wr_base[63:5], 5'b0};
                        wr_cur_addr          <= {reg_wr_base[63:5], 5'b0};
                        wr_lfsr              <= reg_prbs_seed | 32'h0000_0001;
                        wr_period_rem        <= reg_period_cycles - 32'd1;
                        wr_pace_credits      <= 16'd1;
                        wr_credits_rem       <= (reg_total_bursts > 32'd1) ? (reg_total_bursts - 32'd1) : 32'd0;
                        wr_credit_add_q      <= 1'b0;
                        wr_credits_avail_q   <= (reg_total_bursts > 32'd1);
                        wr_period_zero_cfg   <= (reg_period_cycles <= 32'd1);

                        rd_x                 <= 16'd0;
                        rd_y                 <= 16'd0;
                        rd_x_rem             <= eff_nx - 16'd1;
                        rd_y_rem             <= eff_ny - 16'd1;
                        rd_row_addr          <= {reg_rd_base[63:5], 5'b0};
                        rd_cur_addr          <= {reg_rd_base[63:5], 5'b0};
                        rd_lfsr              <= reg_prbs_seed | 32'h0000_0001;
                        rd_period_rem        <= reg_period_cycles - 32'd1;
                        rd_pace_credits      <= 16'd1;
                        rd_credits_rem       <= (reg_total_bursts > 32'd1) ? (reg_total_bursts - 32'd1) : 32'd0;
                        rd_credit_add_q      <= 1'b0;
                        rd_credits_avail_q   <= (reg_total_bursts > 32'd1);
                        rd_period_zero_cfg   <= (reg_period_cycles <= 32'd1);

                        stagger_cnt          <= reg_stagger_cycles - 32'd1;
                        ts_cycle_cnt         <= 32'd0;

                        if ((reg_total_bursts == 32'd0) || (reg_cfg[9:8] == 2'b00)) begin
                            state <= ST_DONE;
                        end else if (reg_stagger_cycles != 32'd0) begin
                            state <= ST_STAGGER;
                        end else begin
                            state <= ST_ACTIVE;
                        end
                    end
                end

                ST_STAGGER: begin
                    if (stagger_cnt == 32'd0) begin
                        state <= ST_ACTIVE;
                    end else begin
                        stagger_cnt <= stagger_cnt - 32'd1;
                    end
                end

                ST_ACTIVE: begin
                    ts_cycle_cnt <= ts_cycle_cnt + 32'd1;

                    case ({aw_fifo_push, wr_ts_pop})
                        2'b10:   cur_wr_inflight <= cur_wr_inflight + 6'd1;
                        2'b01:   cur_wr_inflight <= cur_wr_inflight - 6'd1;
                        default: cur_wr_inflight <= cur_wr_inflight;
                    endcase

                    case ({ar_fifo_push, r_exp_pop})
                        2'b10:   cur_rd_inflight <= cur_rd_inflight + 6'd1;
                        2'b01:   cur_rd_inflight <= cur_rd_inflight - 6'd1;
                        default: cur_rd_inflight <= cur_rd_inflight;
                    endcase

                    if (wr_ts_pop) begin
                        b_rem_cnt <= b_rem_cnt - 32'd1;
                        if (b_rem_cnt == 32'd1) wr_b_done_q <= 1'b1;
                    end
                    if (r_exp_pop) begin
                        r_rem_cnt <= r_rem_cnt - 32'd1;
                        if (r_rem_cnt == 32'd1) rd_r_done_q <= 1'b1;
                    end

                    // Write periodic pacer (2-stage pipelined @ 400 MHz)
                    if (!wr_period_zero_cfg) begin
                        wr_credit_add_q <= 1'b0;
                        if (wr_credits_avail_q) begin
                            if (wr_period_rem == 32'd0) begin
                                wr_period_rem   <= cfg_period;
                                wr_credit_add_q <= 1'b1;
                                wr_credits_rem  <= wr_credits_rem - 32'd1;
                                if (wr_credits_rem == 32'd1) begin
                                    wr_credits_avail_q <= 1'b0;
                                end
                            end else begin
                                wr_period_rem <= wr_period_rem - 32'd1;
                            end
                        end
                        case ({wr_credit_add_q, aw_fifo_push})
                            2'b10:   if (wr_pace_credits != 16'hFFFF)
                                         wr_pace_credits <= wr_pace_credits + 16'd1;
                            2'b01:   wr_pace_credits <= wr_pace_credits - 16'd1;
                            default: wr_pace_credits <= wr_pace_credits;
                        endcase
                    end

                    // Read periodic pacer (2-stage pipelined @ 400 MHz)
                    if (!rd_period_zero_cfg) begin
                        rd_credit_add_q <= 1'b0;
                        if (rd_credits_avail_q) begin
                            if (rd_period_rem == 32'd0) begin
                                rd_period_rem   <= cfg_period;
                                rd_credit_add_q <= 1'b1;
                                rd_credits_rem  <= rd_credits_rem - 32'd1;
                                if (rd_credits_rem == 32'd1) begin
                                    rd_credits_avail_q <= 1'b0;
                                end
                            end else begin
                                rd_period_rem <= rd_period_rem - 32'd1;
                            end
                        end
                        case ({rd_credit_add_q, ar_fifo_push})
                            2'b10:   if (rd_pace_credits != 16'hFFFF)
                                         rd_pace_credits <= rd_pace_credits + 16'd1;
                            2'b01:   rd_pace_credits <= rd_pace_credits - 16'd1;
                            default: rd_pace_credits <= rd_pace_credits;
                        endcase
                    end

                    // Advance Write Address Iterator (multiplier-free 64b addition)
                    if (aw_fifo_push) begin
                        wr_bursts_rem <= wr_bursts_rem - 32'd1;
                        if (wr_bursts_rem == 32'd1) wr_has_bursts <= 1'b0;
                        wr_lfsr <= xorshift32(wr_lfsr);
                        if (wr_x_rem != 16'd0) begin
                            wr_x        <= wr_x + 16'd1;
                            wr_x_rem    <= wr_x_rem - 16'd1;
                            wr_cur_addr <= wr_cur_addr + cfg_stride_x;
                        end else begin
                            wr_x     <= 16'd0;
                            wr_x_rem <= cfg_nx - 16'd1;
                            if (wr_y_rem != 16'd0) begin
                                wr_y        <= wr_y + 16'd1;
                                wr_y_rem    <= wr_y_rem - 16'd1;
                                wr_row_addr <= wr_row_addr + cfg_stride_y;
                                wr_cur_addr <= wr_row_addr + cfg_stride_y;
                            end else begin
                                wr_y        <= 16'd0;
                                wr_y_rem    <= cfg_ny - 16'd1;
                                wr_row_addr <= cfg_wr_base;
                                wr_cur_addr <= cfg_wr_base;
                            end
                        end
                    end

                    // Advance Read Address Iterator (multiplier-free 64b addition)
                    if (ar_fifo_push) begin
                        rd_bursts_rem <= rd_bursts_rem - 32'd1;
                        if (rd_bursts_rem == 32'd1) rd_has_bursts <= 1'b0;
                        rd_lfsr <= xorshift32(rd_lfsr);
                        if (rd_x_rem != 16'd0) begin
                            rd_x        <= rd_x + 16'd1;
                            rd_x_rem    <= rd_x_rem - 16'd1;
                            rd_cur_addr <= rd_cur_addr + cfg_stride_x;
                        end else begin
                            rd_x     <= 16'd0;
                            rd_x_rem <= cfg_nx - 16'd1;
                            if (rd_y_rem != 16'd0) begin
                                rd_y        <= rd_y + 16'd1;
                                rd_y_rem    <= rd_y_rem - 16'd1;
                                rd_row_addr <= rd_row_addr + cfg_stride_y;
                                rd_cur_addr <= rd_row_addr + cfg_stride_y;
                            end else begin
                                rd_y        <= 16'd0;
                                rd_y_rem    <= cfg_ny - 16'd1;
                                rd_row_addr <= cfg_rd_base;
                                rd_cur_addr <= cfg_rd_base;
                            end
                        end
                    end

                    if (wr_all_done && rd_all_done) begin
                        state <= ST_DONE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Registered W-Channel Beat Streamer (Zero-Bubble Back-to-Back Output FF)
    // -------------------------------------------------------------------------
    logic [7:0] w_beat_cnt;
    wire        w_pipe_rdy = !m_axi_wvalid || m_axi_wready;

    assign w_fifo_pop = (state == ST_ACTIVE) && w_fifo_valid && w_pipe_rdy &&
                        (w_beat_cnt == cfg_burst_len);

    always_ff @(posedge aclk) begin
        if (!aresetn || soft_rst_any || (state == ST_IDLE)) begin
            m_axi_wvalid <= 1'b0;
            m_axi_wlast  <= 1'b0;
            m_axi_wdata  <= '0;
            w_beat_cnt   <= 8'd0;
        end else if (state == ST_ACTIVE) begin
            if (w_pipe_rdy) begin
                if (w_fifo_valid) begin
                    m_axi_wvalid <= 1'b1;
                    m_axi_wdata  <= gen_prbs256(cfg_prbs_seed, w_fifo_addr, w_beat_cnt);
                    m_axi_wlast  <= (w_beat_cnt == cfg_burst_len);
                    if (w_beat_cnt == cfg_burst_len) begin
                        w_beat_cnt <= 8'd0;
                    end else begin
                        w_beat_cnt <= w_beat_cnt + 8'd1;
                    end
                end else begin
                    m_axi_wvalid <= 1'b0;
                    m_axi_wlast  <= 1'b0;
                end
            end
        end else begin
            m_axi_wvalid <= 1'b0;
            m_axi_wlast  <= 1'b0;
            w_beat_cnt   <= 8'd0;
        end
    end

    // -------------------------------------------------------------------------
    // Pipelined Read PRBS Checker & 1-Clock Precision Telemetry Counters
    // -------------------------------------------------------------------------
    logic [7:0]   r_beat_cnt;
    logic         r_chk_vld_q;
    logic [255:0] r_chk_got_q;
    logic [255:0] r_chk_exp_q;
    logic [7:0]   r_chk_lane_err_q;

    logic         wr_lat_vld_q;
    logic [31:0]  wr_lat_val_q;
    logic         rd_lat_vld_q;
    logic [31:0]  rd_lat_val_q;

    logic [63:0]  elapsed_cycles;
    logic [63:0]  wr_beats_cnt;
    logic [63:0]  rd_beats_cnt;
    logic [31:0]  aw_stall_cycles;
    logic [31:0]  w_stall_cycles;
    logic [31:0]  ar_stall_cycles;
    logic [31:0]  wr_lat_min;
    logic [31:0]  wr_lat_max;
    logic [63:0]  wr_lat_sum;
    logic [31:0]  rd_lat_min;
    logic [31:0]  rd_lat_max;
    logic [63:0]  rd_lat_sum;
    logic [31:0]  prbs_err_cnt;
    logic [7:0]   wr_resp_err_cnt;
    logic [7:0]   rd_resp_err_cnt;

    // Simulated FFT FIFO occupancy monitor (DSP-free, 2-stage pipelined @ 400 MHz):
    // +1 beat every 8 clocks while active, -1 beat on WVALID && WREADY,
    // tracking peak words in sim_wr_fifo_max_words.
    logic [2:0]   sim_div8_cnt;
    logic         sim_prod_active;
    logic [31:0]  sim_bursts_rem;
    logic [7:0]   sim_beats_rem;
    logic [31:0]  sim_wr_fifo_words;
    logic [31:0]  sim_wr_fifo_max_words;

    wire clear_telemetry = soft_rst_any || ((state == ST_IDLE || state == ST_DONE) && start_any);

    always_ff @(posedge aclk) begin
        if (!aresetn || clear_telemetry) begin
            r_beat_cnt            <= 8'd0;
            r_chk_vld_q           <= 1'b0;
            r_chk_got_q           <= '0;
            r_chk_exp_q           <= '0;
            r_chk_lane_err_q      <= 8'd0;
            wr_lat_vld_q          <= 1'b0;
            wr_lat_val_q          <= 32'd0;
            rd_lat_vld_q          <= 1'b0;
            rd_lat_val_q          <= 32'd0;
            elapsed_cycles        <= 64'd0;
            wr_beats_cnt          <= 64'd0;
            rd_beats_cnt          <= 64'd0;
            aw_stall_cycles       <= 32'd0;
            w_stall_cycles        <= 32'd0;
            ar_stall_cycles       <= 32'd0;
            wr_lat_min            <= 32'hFFFF_FFFF;
            wr_lat_max            <= 32'd0;
            wr_lat_sum            <= 64'd0;
            rd_lat_min            <= 32'hFFFF_FFFF;
            rd_lat_max            <= 32'd0;
            rd_lat_sum            <= 64'd0;
            prbs_err_cnt          <= 32'd0;
            wr_resp_err_cnt       <= 8'd0;
            rd_resp_err_cnt       <= 8'd0;
            sim_div8_cnt          <= 3'd0;
            sim_prod_active       <= (reg_total_bursts != 32'd0) && reg_cfg[9];
            sim_bursts_rem        <= (reg_total_bursts != 32'd0) ? (reg_total_bursts - 32'd1) : 32'd0;
            sim_beats_rem         <= init_burst_len;
            sim_wr_fifo_words     <= 32'd0;
            sim_wr_fifo_max_words <= 32'd0;
        end else begin
            // Stage 1: Capture latency deltas and PRBS check operands
            wr_lat_vld_q <= wr_ts_pop;
            wr_lat_val_q <= ts_cycle_cnt - wr_ts_dout;

            rd_lat_vld_q <= rd_ts_pop;
            rd_lat_val_q <= ts_cycle_cnt - rd_ts_dout;

            r_chk_vld_q  <= (state == ST_ACTIVE) && cfg_prbs_check_en &&
                            m_axi_rvalid && m_axi_rready;
            if (m_axi_rvalid && m_axi_rready) begin
                r_chk_got_q <= m_axi_rdata;
                r_chk_exp_q <= gen_prbs256(cfg_prbs_seed, r_exp_addr, r_beat_cnt);
                if (m_axi_rlast) begin
                    r_beat_cnt <= 8'd0;
                end else begin
                    r_beat_cnt <= r_beat_cnt + 8'd1;
                end
            end

            // Stage 2: Accumulate min/max/sum latencies & PRBS mismatches
            if (wr_lat_vld_q) begin
                if (wr_lat_val_q < wr_lat_min) wr_lat_min <= wr_lat_val_q;
                if (wr_lat_val_q > wr_lat_max) wr_lat_max <= wr_lat_val_q;
                wr_lat_sum <= wr_lat_sum + {32'd0, wr_lat_val_q};
            end
            if (rd_lat_vld_q) begin
                if (rd_lat_val_q < rd_lat_min) rd_lat_min <= rd_lat_val_q;
                if (rd_lat_val_q > rd_lat_max) rd_lat_max <= rd_lat_val_q;
                rd_lat_sum <= rd_lat_sum + {32'd0, rd_lat_val_q};
            end
            for (int j = 0; j < 8; j++) begin
                r_chk_lane_err_q[j] <= r_chk_vld_q &&
                                       (r_chk_got_q[j*32 +: 32] != r_chk_exp_q[j*32 +: 32]);
            end
            if (|r_chk_lane_err_q) begin
                if (prbs_err_cnt != 32'hFFFF_FFFF) begin
                    prbs_err_cnt <= prbs_err_cnt + 32'd1;
                end
            end

            // Pipelined peak tracker on registered sim_wr_fifo_words
            if (sim_wr_fifo_words > sim_wr_fifo_max_words) begin
                sim_wr_fifo_max_words <= sim_wr_fifo_words;
            end

            // Active cycle, beat, stall, and simulated FFT FIFO telemetry
            if (state == ST_ACTIVE) begin
                if (!(wr_all_done && rd_all_done)) begin
                    elapsed_cycles <= elapsed_cycles + 64'd1;
                end
                if (m_axi_wvalid && m_axi_wready) begin
                    wr_beats_cnt <= wr_beats_cnt + 64'd1;
                end
                if (m_axi_rvalid && m_axi_rready) begin
                    rd_beats_cnt <= rd_beats_cnt + 64'd1;
                    if ((m_axi_rresp != 2'b00) && (rd_resp_err_cnt != 8'hFF)) begin
                        rd_resp_err_cnt <= rd_resp_err_cnt + 8'd1;
                    end
                end
                if (wr_ts_pop && (m_axi_bresp != 2'b00) && (wr_resp_err_cnt != 8'hFF)) begin
                    wr_resp_err_cnt <= wr_resp_err_cnt + 8'd1;
                end

                if (m_axi_awvalid && !m_axi_awready) aw_stall_cycles <= aw_stall_cycles + 32'd1;
                if (m_axi_wvalid  && !m_axi_wready)  w_stall_cycles  <= w_stall_cycles  + 32'd1;
                if (m_axi_arvalid && !m_axi_arready) ar_stall_cycles <= ar_stall_cycles + 32'd1;

                // Simulated 1-lane 2D-FFT Write FIFO occupancy monitor
                if (wr_en_cfg && !wr_all_done) begin
                    logic sim_inc;
                    logic sim_dec;

                    sim_inc = 1'b0;
                    if (sim_prod_active) begin
                        if (sim_div8_cnt == 3'd7) begin
                            sim_div8_cnt <= 3'd0;
                            sim_inc      = 1'b1;
                            if (sim_beats_rem != 8'd0) begin
                                sim_beats_rem <= sim_beats_rem - 8'd1;
                            end else begin
                                sim_beats_rem <= cfg_burst_len;
                                if (sim_bursts_rem != 32'd0) begin
                                    sim_bursts_rem <= sim_bursts_rem - 32'd1;
                                end else begin
                                    sim_prod_active <= 1'b0;
                                end
                            end
                        end else begin
                            sim_div8_cnt <= sim_div8_cnt + 3'd1;
                        end
                    end

                    sim_dec = m_axi_wvalid && m_axi_wready;
                    case ({sim_inc, sim_dec})
                        2'b10:   sim_wr_fifo_words <= sim_wr_fifo_words + 32'd1;
                        2'b01:   if (sim_wr_fifo_words != 32'd0)
                                     sim_wr_fifo_words <= sim_wr_fifo_words - 32'd1;
                        default: sim_wr_fifo_words <= sim_wr_fifo_words;
                    endcase
                end
            end
        end
    end

    // Wait 2 extra cycles after ST_DONE for registered pipeline counters (r_chk_vld_q -> r_chk_lane_err_q)
    logic done_pipe_d1, done_pipe_d2;
    always_ff @(posedge aclk) begin
        if (!aresetn || clear_telemetry) begin
            done_pipe_d1 <= 1'b0;
            done_pipe_d2 <= 1'b0;
        end else begin
            done_pipe_d1 <= (state == ST_DONE);
            done_pipe_d2 <= done_pipe_d1;
        end
    end

    assign tg_busy        = (state == ST_STAGGER) || (state == ST_ACTIVE) ||
                            ((state == ST_DONE) && !done_pipe_d2);
    assign tg_done        = (state == ST_DONE) && done_pipe_d2;
    assign tg_err_nonzero = (prbs_err_cnt != 32'd0) ||
                            (wr_resp_err_cnt != 8'd0) ||
                            (rd_resp_err_cnt != 8'd0);

    // -------------------------------------------------------------------------
    // Registered CSR Readback Mux
    // -------------------------------------------------------------------------
    wire [31:0] status_word = {
        2'b00, cur_rd_inflight,
        2'b00, cur_wr_inflight,
        6'b0, (rd_resp_err_cnt != 8'd0), (wr_resp_err_cnt != 8'd0),
        4'b0, rd_all_done, wr_all_done, tg_done, tg_busy
    };

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            csr_rd_data <= 32'd0;
        end else if (csr_rd_en) begin
            case (csr_rd_addr[11:2])
                10'h000: csr_rd_data <= 32'd0;
                10'h001: csr_rd_data <= status_word;
                10'h002: csr_rd_data <= reg_cfg;
                10'h003: csr_rd_data <= reg_total_bursts;
                10'h004: csr_rd_data <= reg_wr_base[31:0];
                10'h005: csr_rd_data <= reg_wr_base[63:32];
                10'h006: csr_rd_data <= reg_rd_base[31:0];
                10'h007: csr_rd_data <= reg_rd_base[63:32];
                10'h008: csr_rd_data <= reg_dims;
                10'h009: csr_rd_data <= reg_stride_x;
                10'h00A: csr_rd_data <= reg_stride_y;
                10'h00B: csr_rd_data <= reg_period_cycles;
                10'h00C: csr_rd_data <= reg_stagger_cycles;
                10'h00D: csr_rd_data <= reg_prbs_seed;
                10'h00E: csr_rd_data <= reg_rand_mask;

                // Telemetry (0x080 .. 0x0CC)
                10'h020: csr_rd_data <= elapsed_cycles[31:0];
                10'h021: csr_rd_data <= elapsed_cycles[63:32];
                10'h022: csr_rd_data <= wr_beats_cnt[31:0];
                10'h023: csr_rd_data <= wr_beats_cnt[63:32];
                10'h024: csr_rd_data <= rd_beats_cnt[31:0];
                10'h025: csr_rd_data <= rd_beats_cnt[63:32];
                10'h026: csr_rd_data <= aw_stall_cycles;
                10'h027: csr_rd_data <= w_stall_cycles;
                10'h028: csr_rd_data <= ar_stall_cycles;
                10'h029: csr_rd_data <= wr_lat_min;
                10'h02A: csr_rd_data <= wr_lat_max;
                10'h02B: csr_rd_data <= wr_lat_sum[31:0];
                10'h02C: csr_rd_data <= wr_lat_sum[63:32];
                10'h02D: csr_rd_data <= rd_lat_min;
                10'h02E: csr_rd_data <= rd_lat_max;
                10'h02F: csr_rd_data <= rd_lat_sum[31:0];
                10'h030: csr_rd_data <= rd_lat_sum[63:32];
                10'h031: csr_rd_data <= prbs_err_cnt;
                10'h032: csr_rd_data <= sim_wr_fifo_max_words;
                10'h033: csr_rd_data <= {16'd0, rd_resp_err_cnt, wr_resp_err_cnt};
                default: csr_rd_data <= 32'hDEAD_BEEF;
            endcase
        end
    end

endmodule

`default_nettype wire
