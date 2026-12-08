`timescale 1ns / 1ps

// =============================================================================
// Bank-Aware HBM2e AXI4 Behavioral Responder (Supports PC0 + PC1 per MC)
// Decodes Versal xcvh1582 ROW_BANK_COLUMN_BGO physical mapping:
//   Bit[30]    : Pseudo-Channel Select (0 = PC0, 1 = PC1)
//   Bit[29:15] : RA[14:0] (15-bit Row Address)
//   Bit[14:12] : {SID, BA1, BA0} (8 Bank Sets x 4 Bank Groups = 32 Banks/PC)
//   Bit[11]    : BA3 (BG1)
//   Bit[10:6]  : CA[5:1]
//   Bit[5]     : BA2 (BG0 - 32B beat interleave)
// Models:
//   - Base Page-Hit pipeline latency (~40 cycles @ 400 MHz)
//   - Row-Conflict penalty (+20 cycles PRE+ACT stall when bank_open && open_row != RA,
//     overlapped in background across distinct bank sets via Lookahead Precharge,
//     exposed as full DQ bus stall on back-to-back same-bank row conflicts)
//   - Half-duplex DQ bus per Pseudo-Channel + tRTW/tWTR turnaround (+12 cycles)
// =============================================================================
module axi_hbm2e_bank_responder #(
    parameter int PORT_ID          = 0,
    parameter int PAGE_HIT_LAT     = 40,
    parameter int ROW_CONFLICT_PEN = 20,
    parameter int RW_TURNAROUND    = 12,
    parameter int MC_QUEUE_DEPTH   = 16
) (
    input  logic         aclk,
    input  logic         aresetn,

    input  logic [3:0]   s_axi_awid,
    input  logic [63:0]  s_axi_awaddr,
    input  logic [7:0]   s_axi_awlen,
    input  logic [2:0]   s_axi_awsize,
    input  logic [1:0]   s_axi_awburst,
    input  logic         s_axi_awvalid,
    output logic         s_axi_awready,

    input  logic [255:0] s_axi_wdata,
    input  logic [31:0]  s_axi_wstrb,
    input  logic         s_axi_wlast,
    input  logic         s_axi_wvalid,
    output logic         s_axi_wready,

    output logic [3:0]   s_axi_bid,
    output logic [1:0]   s_axi_bresp,
    output logic         s_axi_bvalid,
    input  logic         s_axi_bready,

    input  logic [3:0]   s_axi_arid,
    input  logic [63:0]  s_axi_araddr,
    input  logic [7:0]   s_axi_arlen,
    input  logic [2:0]   s_axi_arsize,
    input  logic [1:0]   s_axi_arburst,
    input  logic         s_axi_arvalid,
    output logic         s_axi_arready,

    output logic [3:0]   s_axi_rid,
    output logic [255:0] s_axi_rdata,
    output logic [1:0]   s_axi_rresp,
    output logic         s_axi_rlast,
    output logic         s_axi_rvalid,
    input  logic         s_axi_rready
);

    // Sparse associative memory indexed by 32-byte beat address (addr >> 5)
    logic [255:0] mem [longint unsigned];

    // Bank-state & diagnostic counters (accessible from TB)
    bit            bank_open       [0:1][0:7];
    logic [14:0]   open_row        [0:1][0:7];
    longint        bank_free_cycle [0:1][0:7];
    longint        pc_dq_free_cycle[0:1];
    int            pc_last_dir     [0:1]; // 0=none, 1=RD, 2=WR

    int unsigned   stat_wr_page_hits;
    int unsigned   stat_wr_row_conflicts;
    int unsigned   stat_rd_page_hits;
    int unsigned   stat_rd_row_conflicts;
    logic [7:0]    stat_wr_bank_mask;
    logic [7:0]    stat_rd_bank_mask;

    longint        cur_cycle;

    typedef struct {
        logic [3:0]  id;
        logic [63:0] addr;
        logic [7:0]  len;
        longint      dq_start;
        longint      dq_end;
        longint      resp_ready_cycle;
        bit          w_done;
    } wr_txn_t;

    typedef struct {
        logic [3:0]  id;
        logic [63:0] addr;
        logic [7:0]  len;
        longint      first_beat_cycle;
        int          beat_idx;
    } rd_txn_t;

    localparam int Q_CAP = 64;
    wr_txn_t wr_q [0:Q_CAP-1];
    int      wr_q_hd, wr_q_tl, wr_q_cnt;
    int      w_beat_idx;

    wr_txn_t b_q  [0:Q_CAP-1];
    int      b_q_hd, b_q_tl, b_q_cnt;

    rd_txn_t rd_q [0:Q_CAP-1];
    int      rd_q_hd, rd_q_tl, rd_q_cnt;

    function automatic void clear_stats_and_banks();
        for (int pc = 0; pc < 2; pc++) begin
            pc_dq_free_cycle[pc] = 0;
            pc_last_dir[pc]      = 0;
            for (int b = 0; b < 8; b++) begin
                bank_open[pc][b]       = 1'b0;
                open_row[pc][b]        = 15'd0;
                bank_free_cycle[pc][b] = 0;
            end
        end
        stat_wr_page_hits     = 0;
        stat_wr_row_conflicts = 0;
        stat_rd_page_hits     = 0;
        stat_rd_row_conflicts = 0;
        stat_wr_bank_mask     = 8'h00;
        stat_rd_bank_mask     = 8'h00;
    endfunction

    // 4 KiB AXI boundary protocol assertion on every AW & AR handshake
    always @(posedge aclk) begin
        if (aresetn) begin
            if (s_axi_awvalid && s_axi_awready) begin
                longint unsigned start_4k, end_4k;
                start_4k = s_axi_awaddr >> 12;
                end_4k   = (s_axi_awaddr + ((longint'(s_axi_awlen) + 1) * 32) - 1) >> 12;
                if (start_4k != end_4k) begin
                    $fatal(1, "[PORT %0d] AXI4 4KiB BOUNDARY VIOLATION on AW: addr=0x%016x len=%0d",
                           PORT_ID, s_axi_awaddr, s_axi_awlen);
                end
            end
            if (s_axi_arvalid && s_axi_arready) begin
                longint unsigned start_4k, end_4k;
                start_4k = s_axi_araddr >> 12;
                end_4k   = (s_axi_araddr + ((longint'(s_axi_arlen) + 1) * 32) - 1) >> 12;
                if (start_4k != end_4k) begin
                    $fatal(1, "[PORT %0d] AXI4 4KiB BOUNDARY VIOLATION on AR: addr=0x%016x len=%0d",
                           PORT_ID, s_axi_araddr, s_axi_arlen);
                end
            end
        end
    end

    // Combinational ready signals from fixed-size MC ring queues & DQ schedule
    always_comb begin
        s_axi_awready = aresetn && (wr_q_cnt < MC_QUEUE_DEPTH);
        s_axi_arready = aresetn && (rd_q_cnt < MC_QUEUE_DEPTH);

        // W channel accepts immediately into MC write data buffer for first 2 queued bursts,
        // and paces against scheduled DQ start time once buffer fills so Row Conflict DQ stalls
        // propagate realistically back onto WREADY.
        if (!aresetn || (wr_q_cnt == 0)) begin
            s_axi_wready = 1'b0;
        end else if (wr_q_cnt <= 2) begin
            s_axi_wready = 1'b1;
        end else begin
            s_axi_wready = (cur_cycle >= (wr_q[wr_q_hd].dq_start - 32));
        end
    end

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            cur_cycle    <= 0;
            wr_q_hd      <= 0;
            wr_q_tl      <= 0;
            wr_q_cnt     <= 0;
            b_q_hd       <= 0;
            b_q_tl       <= 0;
            b_q_cnt      <= 0;
            rd_q_hd      <= 0;
            rd_q_tl      <= 0;
            rd_q_cnt     <= 0;
            w_beat_idx   <= 0;
            s_axi_bvalid <= 1'b0;
            s_axi_bid    <= '0;
            s_axi_bresp  <= 2'b00;
            s_axi_rvalid <= 1'b0;
            s_axi_rid    <= '0;
            s_axi_rdata  <= '0;
            s_axi_rresp  <= 2'b00;
            s_axi_rlast  <= 1'b0;
            clear_stats_and_banks();
        end else begin
            int next_wr_cnt, next_b_cnt, next_rd_cnt;
            next_wr_cnt = wr_q_cnt;
            next_b_cnt  = b_q_cnt;
            next_rd_cnt = rd_q_cnt;
            cur_cycle <= cur_cycle + 1;

            // -----------------------------------------------------------------
            // 1. Accept AW & Schedule on HBM2e Bank / Pseudo-Channel DQ Bus
            // -----------------------------------------------------------------
            if (s_axi_awvalid && s_axi_awready) begin
                int          pc;
                logic [2:0]  bset;
                logic [14:0] ra;
                int          pen;
                int          turn;
                longint      b_prep;
                longint      dq_st;
                longint      dq_en;
                wr_txn_t     wt;

                pc   = s_axi_awaddr[30];
                bset = s_axi_awaddr[14:12];
                ra   = s_axi_awaddr[29:15];
                stat_wr_bank_mask[bset] <= 1'b1;

                if (bank_open[pc][bset] && (open_row[pc][bset] != ra)) begin
                    pen = ROW_CONFLICT_PEN;
                    stat_wr_row_conflicts <= stat_wr_row_conflicts + 1;
                end else begin
                    pen = 0;
                    stat_wr_page_hits <= stat_wr_page_hits + 1;
                end
                bank_open[pc][bset] = 1'b1;
                open_row[pc][bset]  = ra;

                b_prep = (((cur_cycle + PAGE_HIT_LAT) > bank_free_cycle[pc][bset]) ?
                          (cur_cycle + PAGE_HIT_LAT) : bank_free_cycle[pc][bset]) + pen;
                turn   = (pc_last_dir[pc] == 1) ? RW_TURNAROUND : 0;
                dq_st  = b_prep;
                if ((pc_dq_free_cycle[pc] + turn) > dq_st) begin
                    dq_st = pc_dq_free_cycle[pc] + turn;
                end
                dq_en = dq_st + longint'(s_axi_awlen) + 1;

                bank_free_cycle[pc][bset] = dq_en;
                pc_dq_free_cycle[pc]      = dq_en;
                pc_last_dir[pc]           = 2;

                wt.id               = s_axi_awid;
                wt.addr             = s_axi_awaddr;
                wt.len              = s_axi_awlen;
                wt.dq_start         = dq_st;
                wt.dq_end           = dq_en;
                wt.resp_ready_cycle = dq_en - 1;
                wt.w_done           = 1'b0;
                wr_q[wr_q_tl] <= wt;
                wr_q_tl       <= (wr_q_tl + 1) % Q_CAP;
                next_wr_cnt   = next_wr_cnt + 1;
            end

            // -----------------------------------------------------------------
            // 2. Accept W Data Beats & Commit to Associative HBM Array
            // -----------------------------------------------------------------
            if (s_axi_wvalid && s_axi_wready && (wr_q_cnt > 0)) begin
                longint unsigned beat_key;
                logic [255:0]    cur_word;
                beat_key = (wr_q[wr_q_hd].addr >> 5) + w_beat_idx;
                cur_word = mem.exists(beat_key) ? mem[beat_key] : 256'd0;
                for (int b = 0; b < 32; b++) begin
                    if (s_axi_wstrb[b]) cur_word[b*8 +: 8] = s_axi_wdata[b*8 +: 8];
                end
                mem[beat_key] = cur_word;

                if (s_axi_wlast) begin
                    wr_txn_t done_wt;
                    done_wt = wr_q[wr_q_hd];
                    if (cur_cycle > done_wt.resp_ready_cycle) begin
                        done_wt.resp_ready_cycle = cur_cycle;
                    end
                    wr_q_hd     <= (wr_q_hd + 1) % Q_CAP;
                    next_wr_cnt = next_wr_cnt - 1;

                    b_q[b_q_tl] <= done_wt;
                    b_q_tl      <= (b_q_tl + 1) % Q_CAP;
                    next_b_cnt  = next_b_cnt + 1;
                    w_beat_idx  <= 0;
                end else begin
                    w_beat_idx <= w_beat_idx + 1;
                end
            end

            // -----------------------------------------------------------------
            // 3. Drive B Response When Scheduled HBM Write Completes
            // -----------------------------------------------------------------
            if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid <= 1'b0;
            end
            if ((!s_axi_bvalid || s_axi_bready) && (b_q_cnt > 0) &&
                (cur_cycle >= b_q[b_q_hd].resp_ready_cycle)) begin
                s_axi_bvalid <= 1'b1;
                s_axi_bid    <= b_q[b_q_hd].id;
                s_axi_bresp  <= 2'b00;
                b_q_hd       <= (b_q_hd + 1) % Q_CAP;
                next_b_cnt   = next_b_cnt - 1;
            end

            // -----------------------------------------------------------------
            // 4. Accept AR & Schedule on HBM2e Bank / Pseudo-Channel DQ Bus
            // -----------------------------------------------------------------
            if (s_axi_arvalid && s_axi_arready) begin
                int          pc;
                logic [2:0]  bset;
                logic [14:0] ra;
                int          pen;
                int          turn;
                longint      b_prep;
                longint      dq_st;
                longint      dq_en;
                rd_txn_t     rt;

                pc   = s_axi_araddr[30];
                bset = s_axi_araddr[14:12];
                ra   = s_axi_araddr[29:15];
                stat_rd_bank_mask[bset] <= 1'b1;

                if (bank_open[pc][bset] && (open_row[pc][bset] != ra)) begin
                    pen = ROW_CONFLICT_PEN;
                    stat_rd_row_conflicts <= stat_rd_row_conflicts + 1;
                end else begin
                    pen = 0;
                    stat_rd_page_hits <= stat_rd_page_hits + 1;
                end
                bank_open[pc][bset] = 1'b1;
                open_row[pc][bset]  = ra;

                b_prep = (((cur_cycle + PAGE_HIT_LAT - 1) > bank_free_cycle[pc][bset]) ?
                          (cur_cycle + PAGE_HIT_LAT - 1) : bank_free_cycle[pc][bset]) + pen;
                turn   = (pc_last_dir[pc] == 2) ? RW_TURNAROUND : 0;
                dq_st  = b_prep;
                if ((pc_dq_free_cycle[pc] + turn) > dq_st) begin
                    dq_st = pc_dq_free_cycle[pc] + turn;
                end
                dq_en = dq_st + longint'(s_axi_arlen) + 1;

                bank_free_cycle[pc][bset] = dq_en;
                pc_dq_free_cycle[pc]      = dq_en;
                pc_last_dir[pc]           = 1;

                rt.id               = s_axi_arid;
                rt.addr             = s_axi_araddr;
                rt.len              = s_axi_arlen;
                rt.first_beat_cycle = dq_st;
                rt.beat_idx         = 0;
                rd_q[rd_q_tl] <= rt;
                rd_q_tl       <= (rd_q_tl + 1) % Q_CAP;
                next_rd_cnt   = next_rd_cnt + 1;
            end

            // -----------------------------------------------------------------
            // 5. Stream R Data Beats According to Scheduled HBM DQ Window
            // -----------------------------------------------------------------
            if (!s_axi_rvalid || s_axi_rready) begin
                if ((rd_q_cnt > 0) && (cur_cycle >= rd_q[rd_q_hd].first_beat_cycle)) begin
                    longint unsigned beat_key;
                    beat_key     = (rd_q[rd_q_hd].addr >> 5) + rd_q[rd_q_hd].beat_idx;
                    s_axi_rvalid <= 1'b1;
                    s_axi_rid    <= rd_q[rd_q_hd].id;
                    s_axi_rdata  <= mem.exists(beat_key) ? mem[beat_key] : 256'd0;
                    s_axi_rresp  <= 2'b00;
                    s_axi_rlast  <= (rd_q[rd_q_hd].beat_idx == rd_q[rd_q_hd].len);
                    if (rd_q[rd_q_hd].beat_idx == rd_q[rd_q_hd].len) begin
                        rd_q_hd     <= (rd_q_hd + 1) % Q_CAP;
                        next_rd_cnt = next_rd_cnt - 1;
                    end else begin
                        rd_q[rd_q_hd].beat_idx <= rd_q[rd_q_hd].beat_idx + 1;
                    end
                end else begin
                    s_axi_rvalid <= 1'b0;
                    s_axi_rlast  <= 1'b0;
                end
            end

            wr_q_cnt <= next_wr_cnt;
            b_q_cnt  <= next_b_cnt;
            rd_q_cnt <= next_rd_cnt;
        end
    end

endmodule

// =============================================================================
// Top-Level xsim Testbench for hbm_bench_top_wrapper (6 Ports @ 400 MHz)
// =============================================================================
module tb_hbm_bench_tg;

    localparam int NUM_PORTS = 6;
    localparam realtime CLK_PERIOD_NS = 2.5; // 400 MHz

    logic        aclk;
    logic        aresetn;

    // AXI4-Lite Control Bus
    logic [15:0] s_axi_ctrl_awaddr;
    logic [2:0]  s_axi_ctrl_awprot;
    logic        s_axi_ctrl_awvalid;
    wire         s_axi_ctrl_awready;
    logic [31:0] s_axi_ctrl_wdata;
    logic [3:0]  s_axi_ctrl_wstrb;
    logic        s_axi_ctrl_wvalid;
    wire         s_axi_ctrl_wready;
    wire  [1:0]  s_axi_ctrl_bresp;
    wire         s_axi_ctrl_bvalid;
    logic        s_axi_ctrl_bready;
    logic [15:0] s_axi_ctrl_araddr;
    logic [2:0]  s_axi_ctrl_arprot;
    logic        s_axi_ctrl_arvalid;
    wire         s_axi_ctrl_arready;
    wire  [31:0] s_axi_ctrl_rdata;
    wire  [1:0]  s_axi_ctrl_rresp;
    wire         s_axi_ctrl_rvalid;
    logic        s_axi_ctrl_rready;

    // 6-Port AXI4 Signals
    wire [3:0]   m_awid    [0:NUM_PORTS-1];
    wire [63:0]  m_awaddr  [0:NUM_PORTS-1];
    wire [7:0]   m_awlen   [0:NUM_PORTS-1];
    wire [2:0]   m_awsize  [0:NUM_PORTS-1];
    wire [1:0]   m_awburst [0:NUM_PORTS-1];
    wire         m_awlock  [0:NUM_PORTS-1];
    wire [3:0]   m_awcache [0:NUM_PORTS-1];
    wire [2:0]   m_awprot  [0:NUM_PORTS-1];
    wire [3:0]   m_awqos   [0:NUM_PORTS-1];
    wire [3:0]   m_awregion[0:NUM_PORTS-1];
    wire         m_awvalid [0:NUM_PORTS-1];
    wire         m_awready [0:NUM_PORTS-1];

    wire [255:0] m_wdata   [0:NUM_PORTS-1];
    wire [31:0]  m_wstrb   [0:NUM_PORTS-1];
    wire         m_wlast   [0:NUM_PORTS-1];
    wire         m_wvalid  [0:NUM_PORTS-1];
    wire         m_wready  [0:NUM_PORTS-1];

    wire [3:0]   m_bid     [0:NUM_PORTS-1];
    wire [1:0]   m_bresp   [0:NUM_PORTS-1];
    wire         m_bvalid  [0:NUM_PORTS-1];
    wire         m_bready  [0:NUM_PORTS-1];

    wire [3:0]   m_arid    [0:NUM_PORTS-1];
    wire [63:0]  m_araddr  [0:NUM_PORTS-1];
    wire [7:0]   m_arlen   [0:NUM_PORTS-1];
    wire [2:0]   m_arsize  [0:NUM_PORTS-1];
    wire [1:0]   m_arburst [0:NUM_PORTS-1];
    wire         m_arlock  [0:NUM_PORTS-1];
    wire [3:0]   m_arcache [0:NUM_PORTS-1];
    wire [2:0]   m_arprot  [0:NUM_PORTS-1];
    wire [3:0]   m_arqos   [0:NUM_PORTS-1];
    wire [3:0]   m_arregion[0:NUM_PORTS-1];
    wire         m_arvalid [0:NUM_PORTS-1];
    wire         m_arready [0:NUM_PORTS-1];

    wire [3:0]   m_rid     [0:NUM_PORTS-1];
    wire [255:0] m_rdata   [0:NUM_PORTS-1];
    wire [1:0]   m_rresp   [0:NUM_PORTS-1];
    wire         m_rlast   [0:NUM_PORTS-1];
    wire         m_rvalid  [0:NUM_PORTS-1];
    wire         m_rready  [0:NUM_PORTS-1];

    // Instantiate the Verilog-2001 Vivado BD Wrapper directly to verify wrapper wiring!
    hbm_bench_top_wrapper u_dut (
        .aclk               (aclk),
        .aresetn            (aresetn),
        .s_axi_ctrl_awaddr  (s_axi_ctrl_awaddr),
        .s_axi_ctrl_awprot  (s_axi_ctrl_awprot),
        .s_axi_ctrl_awvalid (s_axi_ctrl_awvalid),
        .s_axi_ctrl_awready (s_axi_ctrl_awready),
        .s_axi_ctrl_wdata   (s_axi_ctrl_wdata),
        .s_axi_ctrl_wstrb   (s_axi_ctrl_wstrb),
        .s_axi_ctrl_wvalid  (s_axi_ctrl_wvalid),
        .s_axi_ctrl_wready  (s_axi_ctrl_wready),
        .s_axi_ctrl_bresp   (s_axi_ctrl_bresp),
        .s_axi_ctrl_bvalid  (s_axi_ctrl_bvalid),
        .s_axi_ctrl_bready  (s_axi_ctrl_bready),
        .s_axi_ctrl_araddr  (s_axi_ctrl_araddr),
        .s_axi_ctrl_arprot  (s_axi_ctrl_arprot),
        .s_axi_ctrl_arvalid (s_axi_ctrl_arvalid),
        .s_axi_ctrl_arready (s_axi_ctrl_arready),
        .s_axi_ctrl_rdata   (s_axi_ctrl_rdata),
        .s_axi_ctrl_rresp   (s_axi_ctrl_rresp),
        .s_axi_ctrl_rvalid  (s_axi_ctrl_rvalid),
        .s_axi_ctrl_rready  (s_axi_ctrl_rready),

        .m0_axi_awid(m_awid[0]), .m0_axi_awaddr(m_awaddr[0]), .m0_axi_awlen(m_awlen[0]), .m0_axi_awsize(m_awsize[0]),
        .m0_axi_awburst(m_awburst[0]), .m0_axi_awlock(m_awlock[0]), .m0_axi_awcache(m_awcache[0]), .m0_axi_awprot(m_awprot[0]),
        .m0_axi_awqos(m_awqos[0]), .m0_axi_awregion(m_awregion[0]), .m0_axi_awvalid(m_awvalid[0]), .m0_axi_awready(m_awready[0]),
        .m0_axi_wdata(m_wdata[0]), .m0_axi_wstrb(m_wstrb[0]), .m0_axi_wlast(m_wlast[0]), .m0_axi_wvalid(m_wvalid[0]), .m0_axi_wready(m_wready[0]),
        .m0_axi_bid(m_bid[0]), .m0_axi_bresp(m_bresp[0]), .m0_axi_bvalid(m_bvalid[0]), .m0_axi_bready(m_bready[0]),
        .m0_axi_arid(m_arid[0]), .m0_axi_araddr(m_araddr[0]), .m0_axi_arlen(m_arlen[0]), .m0_axi_arsize(m_arsize[0]),
        .m0_axi_arburst(m_arburst[0]), .m0_axi_arlock(m_arlock[0]), .m0_axi_arcache(m_arcache[0]), .m0_axi_arprot(m_arprot[0]),
        .m0_axi_arqos(m_arqos[0]), .m0_axi_arregion(m_arregion[0]), .m0_axi_arvalid(m_arvalid[0]), .m0_axi_arready(m_arready[0]),
        .m0_axi_rid(m_rid[0]), .m0_axi_rdata(m_rdata[0]), .m0_axi_rresp(m_rresp[0]), .m0_axi_rlast(m_rlast[0]), .m0_axi_rvalid(m_rvalid[0]), .m0_axi_rready(m_rready[0]),

        .m1_axi_awid(m_awid[1]), .m1_axi_awaddr(m_awaddr[1]), .m1_axi_awlen(m_awlen[1]), .m1_axi_awsize(m_awsize[1]),
        .m1_axi_awburst(m_awburst[1]), .m1_axi_awlock(m_awlock[1]), .m1_axi_awcache(m_awcache[1]), .m1_axi_awprot(m_awprot[1]),
        .m1_axi_awqos(m_awqos[1]), .m1_axi_awregion(m_awregion[1]), .m1_axi_awvalid(m_awvalid[1]), .m1_axi_awready(m_awready[1]),
        .m1_axi_wdata(m_wdata[1]), .m1_axi_wstrb(m_wstrb[1]), .m1_axi_wlast(m_wlast[1]), .m1_axi_wvalid(m_wvalid[1]), .m1_axi_wready(m_wready[1]),
        .m1_axi_bid(m_bid[1]), .m1_axi_bresp(m_bresp[1]), .m1_axi_bvalid(m_bvalid[1]), .m1_axi_bready(m_bready[1]),
        .m1_axi_arid(m_arid[1]), .m1_axi_araddr(m_araddr[1]), .m1_axi_arlen(m_arlen[1]), .m1_axi_arsize(m_arsize[1]),
        .m1_axi_arburst(m_arburst[1]), .m1_axi_arlock(m_arlock[1]), .m1_axi_arcache(m_arcache[1]), .m1_axi_arprot(m_arprot[1]),
        .m1_axi_arqos(m_arqos[1]), .m1_axi_arregion(m_arregion[1]), .m1_axi_arvalid(m_arvalid[1]), .m1_axi_arready(m_arready[1]),
        .m1_axi_rid(m_rid[1]), .m1_axi_rdata(m_rdata[1]), .m1_axi_rresp(m_rresp[1]), .m1_axi_rlast(m_rlast[1]), .m1_axi_rvalid(m_rvalid[1]), .m1_axi_rready(m_rready[1]),

        .m2_axi_awid(m_awid[2]), .m2_axi_awaddr(m_awaddr[2]), .m2_axi_awlen(m_awlen[2]), .m2_axi_awsize(m_awsize[2]),
        .m2_axi_awburst(m_awburst[2]), .m2_axi_awlock(m_awlock[2]), .m2_axi_awcache(m_awcache[2]), .m2_axi_awprot(m_awprot[2]),
        .m2_axi_awqos(m_awqos[2]), .m2_axi_awregion(m_awregion[2]), .m2_axi_awvalid(m_awvalid[2]), .m2_axi_awready(m_awready[2]),
        .m2_axi_wdata(m_wdata[2]), .m2_axi_wstrb(m_wstrb[2]), .m2_axi_wlast(m_wlast[2]), .m2_axi_wvalid(m_wvalid[2]), .m2_axi_wready(m_wready[2]),
        .m2_axi_bid(m_bid[2]), .m2_axi_bresp(m_bresp[2]), .m2_axi_bvalid(m_bvalid[2]), .m2_axi_bready(m_bready[2]),
        .m2_axi_arid(m_arid[2]), .m2_axi_araddr(m_araddr[2]), .m2_axi_arlen(m_arlen[2]), .m2_axi_arsize(m_arsize[2]),
        .m2_axi_arburst(m_arburst[2]), .m2_axi_arlock(m_arlock[2]), .m2_axi_arcache(m_arcache[2]), .m2_axi_arprot(m_arprot[2]),
        .m2_axi_arqos(m_arqos[2]), .m2_axi_arregion(m_arregion[2]), .m2_axi_arvalid(m_arvalid[2]), .m2_axi_arready(m_arready[2]),
        .m2_axi_rid(m_rid[2]), .m2_axi_rdata(m_rdata[2]), .m2_axi_rresp(m_rresp[2]), .m2_axi_rlast(m_rlast[2]), .m2_axi_rvalid(m_rvalid[2]), .m2_axi_rready(m_rready[2]),

        .m3_axi_awid(m_awid[3]), .m3_axi_awaddr(m_awaddr[3]), .m3_axi_awlen(m_awlen[3]), .m3_axi_awsize(m_awsize[3]),
        .m3_axi_awburst(m_awburst[3]), .m3_axi_awlock(m_awlock[3]), .m3_axi_awcache(m_awcache[3]), .m3_axi_awprot(m_awprot[3]),
        .m3_axi_awqos(m_awqos[3]), .m3_axi_awregion(m_awregion[3]), .m3_axi_awvalid(m_awvalid[3]), .m3_axi_awready(m_awready[3]),
        .m3_axi_wdata(m_wdata[3]), .m3_axi_wstrb(m_wstrb[3]), .m3_axi_wlast(m_wlast[3]), .m3_axi_wvalid(m_wvalid[3]), .m3_axi_wready(m_wready[3]),
        .m3_axi_bid(m_bid[3]), .m3_axi_bresp(m_bresp[3]), .m3_axi_bvalid(m_bvalid[3]), .m3_axi_bready(m_bready[3]),
        .m3_axi_arid(m_arid[3]), .m3_axi_araddr(m_araddr[3]), .m3_axi_arlen(m_arlen[3]), .m3_axi_arsize(m_arsize[3]),
        .m3_axi_arburst(m_arburst[3]), .m3_axi_arlock(m_arlock[3]), .m3_axi_arcache(m_arcache[3]), .m3_axi_arprot(m_arprot[3]),
        .m3_axi_arqos(m_arqos[3]), .m3_axi_arregion(m_arregion[3]), .m3_axi_arvalid(m_arvalid[3]), .m3_axi_arready(m_arready[3]),
        .m3_axi_rid(m_rid[3]), .m3_axi_rdata(m_rdata[3]), .m3_axi_rresp(m_rresp[3]), .m3_axi_rlast(m_rlast[3]), .m3_axi_rvalid(m_rvalid[3]), .m3_axi_rready(m_rready[3]),

        .m4_axi_awid(m_awid[4]), .m4_axi_awaddr(m_awaddr[4]), .m4_axi_awlen(m_awlen[4]), .m4_axi_awsize(m_awsize[4]),
        .m4_axi_awburst(m_awburst[4]), .m4_axi_awlock(m_awlock[4]), .m4_axi_awcache(m_awcache[4]), .m4_axi_awprot(m_awprot[4]),
        .m4_axi_awqos(m_awqos[4]), .m4_axi_awregion(m_awregion[4]), .m4_axi_awvalid(m_awvalid[4]), .m4_axi_awready(m_awready[4]),
        .m4_axi_wdata(m_wdata[4]), .m4_axi_wstrb(m_wstrb[4]), .m4_axi_wlast(m_wlast[4]), .m4_axi_wvalid(m_wvalid[4]), .m4_axi_wready(m_wready[4]),
        .m4_axi_bid(m_bid[4]), .m4_axi_bresp(m_bresp[4]), .m4_axi_bvalid(m_bvalid[4]), .m4_axi_bready(m_bready[4]),
        .m4_axi_arid(m_arid[4]), .m4_axi_araddr(m_araddr[4]), .m4_axi_arlen(m_arlen[4]), .m4_axi_arsize(m_arsize[4]),
        .m4_axi_arburst(m_arburst[4]), .m4_axi_arlock(m_arlock[4]), .m4_axi_arcache(m_arcache[4]), .m4_axi_arprot(m_arprot[4]),
        .m4_axi_arqos(m_arqos[4]), .m4_axi_arregion(m_arregion[4]), .m4_axi_arvalid(m_arvalid[4]), .m4_axi_arready(m_arready[4]),
        .m4_axi_rid(m_rid[4]), .m4_axi_rdata(m_rdata[4]), .m4_axi_rresp(m_rresp[4]), .m4_axi_rlast(m_rlast[4]), .m4_axi_rvalid(m_rvalid[4]), .m4_axi_rready(m_rready[4]),

        .m5_axi_awid(m_awid[5]), .m5_axi_awaddr(m_awaddr[5]), .m5_axi_awlen(m_awlen[5]), .m5_axi_awsize(m_awsize[5]),
        .m5_axi_awburst(m_awburst[5]), .m5_axi_awlock(m_awlock[5]), .m5_axi_awcache(m_awcache[5]), .m5_axi_awprot(m_awprot[5]),
        .m5_axi_awqos(m_awqos[5]), .m5_axi_awregion(m_awregion[5]), .m5_axi_awvalid(m_awvalid[5]), .m5_axi_awready(m_awready[5]),
        .m5_axi_wdata(m_wdata[5]), .m5_axi_wstrb(m_wstrb[5]), .m5_axi_wlast(m_wlast[5]), .m5_axi_wvalid(m_wvalid[5]), .m5_axi_wready(m_wready[5]),
        .m5_axi_bid(m_bid[5]), .m5_axi_bresp(m_bresp[5]), .m5_axi_bvalid(m_bvalid[5]), .m5_axi_bready(m_bready[5]),
        .m5_axi_arid(m_arid[5]), .m5_axi_araddr(m_araddr[5]), .m5_axi_arlen(m_arlen[5]), .m5_axi_arsize(m_arsize[5]),
        .m5_axi_arburst(m_arburst[5]), .m5_axi_arlock(m_arlock[5]), .m5_axi_arcache(m_arcache[5]), .m5_axi_arprot(m_arprot[5]),
        .m5_axi_arqos(m_arqos[5]), .m5_axi_arregion(m_arregion[5]), .m5_axi_arvalid(m_arvalid[5]), .m5_axi_arready(m_arready[5]),
        .m5_axi_rid(m_rid[5]), .m5_axi_rdata(m_rdata[5]), .m5_axi_rresp(m_rresp[5]), .m5_axi_rlast(m_rlast[5]), .m5_axi_rvalid(m_rvalid[5]), .m5_axi_rready(m_rready[5])
    );

    // 6 HBM2e Bank-Aware Responders (MC0 .. MC5)
    genvar g;
    generate
        for (g = 0; g < NUM_PORTS; g++) begin : gen_hbm_mc
            axi_hbm2e_bank_responder #(
                .PORT_ID          (g),
                .PAGE_HIT_LAT     (40),
                .ROW_CONFLICT_PEN (20),
                .RW_TURNAROUND    (12),
                .MC_QUEUE_DEPTH   (16)
            ) u_mc (
                .aclk          (aclk),
                .aresetn       (aresetn),
                .s_axi_awid    (m_awid[g]),
                .s_axi_awaddr  (m_awaddr[g]),
                .s_axi_awlen   (m_awlen[g]),
                .s_axi_awsize  (m_awsize[g]),
                .s_axi_awburst (m_awburst[g]),
                .s_axi_awvalid (m_awvalid[g]),
                .s_axi_awready (m_awready[g]),
                .s_axi_wdata   (m_wdata[g]),
                .s_axi_wstrb   (m_wstrb[g]),
                .s_axi_wlast   (m_wlast[g]),
                .s_axi_wvalid  (m_wvalid[g]),
                .s_axi_wready  (m_wready[g]),
                .s_axi_bid     (m_bid[g]),
                .s_axi_bresp   (m_bresp[g]),
                .s_axi_bvalid  (m_bvalid[g]),
                .s_axi_bready  (m_bready[g]),
                .s_axi_arid    (m_arid[g]),
                .s_axi_araddr  (m_araddr[g]),
                .s_axi_arlen   (m_arlen[g]),
                .s_axi_arsize  (m_arsize[g]),
                .s_axi_arburst (m_arburst[g]),
                .s_axi_arvalid (m_arvalid[g]),
                .s_axi_arready (m_arready[g]),
                .s_axi_rid     (m_rid[g]),
                .s_axi_rdata   (m_rdata[g]),
                .s_axi_rresp   (m_rresp[g]),
                .s_axi_rlast   (m_rlast[g]),
                .s_axi_rvalid  (m_rvalid[g]),
                .s_axi_rready  (m_rready[g])
            );
        end
    endgenerate

    // 400 MHz Clock Generator
    initial aclk = 1'b0;
    always #(CLK_PERIOD_NS / 2.0) aclk = ~aclk;

    // -------------------------------------------------------------------------
    // AXI4-Lite Master Helper Tasks
    // -------------------------------------------------------------------------
    function automatic [15:0] port_reg(input int port, input [11:0] ofs);
        port_reg = 16'h1000 * (port + 1) + {4'h0, ofs};
    endfunction

    task automatic csr_write(input [15:0] addr, input [31:0] data);
        bit aw_done, w_done;
        begin
            @(posedge aclk);
            s_axi_ctrl_awaddr  <= addr;
            s_axi_ctrl_awprot  <= 3'b000;
            s_axi_ctrl_awvalid <= 1'b1;
            s_axi_ctrl_wdata   <= data;
            s_axi_ctrl_wstrb   <= 4'hF;
            s_axi_ctrl_wvalid  <= 1'b1;
            s_axi_ctrl_bready  <= 1'b1;
            aw_done = 0;
            w_done  = 0;
            while (!aw_done || !w_done) begin
                @(posedge aclk);
                if (s_axi_ctrl_awvalid && s_axi_ctrl_awready) begin
                    s_axi_ctrl_awvalid <= 1'b0;
                    aw_done = 1;
                end
                if (s_axi_ctrl_wvalid && s_axi_ctrl_wready) begin
                    s_axi_ctrl_wvalid <= 1'b0;
                    w_done = 1;
                end
            end
            while (!s_axi_ctrl_bvalid) @(posedge aclk);
            @(posedge aclk);
            s_axi_ctrl_bready <= 1'b0;
        end
    endtask

    task automatic csr_read(input [15:0] addr, output [31:0] data);
        begin
            @(posedge aclk);
            s_axi_ctrl_araddr  <= addr;
            s_axi_ctrl_arprot  <= 3'b000;
            s_axi_ctrl_arvalid <= 1'b1;
            s_axi_ctrl_rready  <= 1'b1;
            do @(posedge aclk); while (!(s_axi_ctrl_arvalid && s_axi_ctrl_arready));
            s_axi_ctrl_arvalid <= 1'b0;
            while (!s_axi_ctrl_rvalid) @(posedge aclk);
            data = s_axi_ctrl_rdata;
            @(posedge aclk);
            s_axi_ctrl_rready <= 1'b0;
        end
    endtask

    task automatic csr_write64(input [15:0] addr_lo, input [63:0] val);
        begin
            csr_write(addr_lo,          val[31:0]);
            csr_write(addr_lo + 16'h04, val[63:32]);
        end
    endtask

    task automatic csr_read64(input [15:0] addr_lo, output [63:0] val);
        logic [31:0] lo, hi;
        begin
            csr_read(addr_lo,          lo);
            csr_read(addr_lo + 16'h04, hi);
            val = {hi, lo};
        end
    endtask

    function automatic [31:0] pack_cfg(
        input [7:0] burst_len,
        input [1:0] rw_mode,
        input [1:0] addr_mode,
        input       prbs_chk,
        input       xor_rd_trans,
        input [5:0] max_os,
        input [4:0] lane_ofs
    );
        pack_cfg = {3'b000, lane_ofs, 2'b00, max_os, 2'b00, xor_rd_trans, prbs_chk, addr_mode, rw_mode, burst_len};
    endfunction

    task automatic wait_port_done(input int p, input int timeout_polls = 20000);
        logic [31:0] st;
        int polls;
        begin
            polls = 0;
            do begin
                csr_read(port_reg(p, 12'h004), st);
                polls++;
                if (polls > timeout_polls) begin
                    $fatal(1, "Timeout waiting for port %0d done (status=0x%08x)", p, st);
                end
            end while (st[1] != 1'b1);
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Verification Suite
    // -------------------------------------------------------------------------
    initial begin
        logic [31:0] r32, err_cnt, w_stall_std, w_stall_xor, fifo_std, fifo_xor;
        logic [31:0] lat_min_hit, lat_min_miss, lat_max_std, lat_max_xor;
        logic [63:0] cyc_std, cyc_xor, beats_std, beats_xor, lat_sum_std, lat_sum_xor;
        logic [63:0] cyc_same_pc, cyc_split_pc, wr_b_same, rd_b_same, wr_b_split, rd_b_split;
        logic [63:0] gbl_cyc;
        real         bw_std_gbs, bw_xor_gbs, bw_same_tot, bw_split_tot, bw_6p_tot;

        s_axi_ctrl_awaddr  = '0;
        s_axi_ctrl_awprot  = '0;
        s_axi_ctrl_awvalid = 1'b0;
        s_axi_ctrl_wdata   = '0;
        s_axi_ctrl_wstrb   = '0;
        s_axi_ctrl_wvalid  = 1'b0;
        s_axi_ctrl_bready  = 1'b0;
        s_axi_ctrl_araddr  = '0;
        s_axi_ctrl_arprot  = '0;
        s_axi_ctrl_arvalid = 1'b0;
        s_axi_ctrl_rready  = 1'b0;

        aresetn = 1'b0;
        repeat (20) @(posedge aclk);
        aresetn = 1'b1;
        repeat (10) @(posedge aclk);

        $display("========================================================================");
        $display(" VHK158 HBM2e Benchmark Traffic Generator xsim Verification (@ 400 MHz)");
        $display("========================================================================");

        // ---------------------------------------------------------------------
        // TEST 0: Global CSR Sanity & 4 KiB Boundary Clamping Verification
        // ---------------------------------------------------------------------
        csr_read(16'h0000, r32);
        if (r32 !== 32'h4842_4D31) $fatal(1, "Bad GBL_ID_VER: 0x%08x", r32);
        csr_read(16'h0004, r32);
        if (r32 !== 32'h0190_0006) $fatal(1, "Bad GBL_PORT_INFO: 0x%08x", r32);
        csr_write(16'h001C, 32'hCAFE_F00D);
        csr_read(16'h001C, r32);
        if (r32 !== 32'hCAFE_F00D) $fatal(1, "Bad GBL_SCRATCH: 0x%08x", r32);
        $display("[PASS] Test 0a: Global CSR ID=0x48424D31 ('HBM1'), 400MHz, 6 Ports verified.");

        // Intentionally pass misaligned base_addr + 0xFE0 with burst_len=127 -> must auto-clamp to 4KiB!
        csr_write64(port_reg(0, 12'h010), 64'h0000_0040_0000_0FE0);
        csr_write(port_reg(0, 12'h008), pack_cfg(8'd127, 2'b10, 2'd0, 1'b0, 1'b0, 6'd4, 5'd0));
        csr_write(port_reg(0, 12'h00C), 32'd4);
        csr_write(port_reg(0, 12'h000), 32'h1);
        wait_port_done(0);
        $display("[PASS] Test 0b: 4 KiB AXI boundary auto-alignment verified (zero boundary crossings).");

        // ---------------------------------------------------------------------
        // TEST 1a: Single-Beat Page Hit (~40 cyc) vs Row Conflict (+20 cyc = ~60 cyc)
        // ---------------------------------------------------------------------
        gen_hbm_mc[0].u_mc.clear_stats_and_banks();
        // +4 KiB stride, 8 bursts -> sweeps 8 bank sets (0 Row Conflicts)
        csr_write64(port_reg(0, 12'h018), 64'h0000_0040_0000_0000);
        csr_write(port_reg(0, 12'h020), {16'd1, 16'd8});
        csr_write(port_reg(0, 12'h024), 32'h0000_1000);
        csr_write(port_reg(0, 12'h008), pack_cfg(8'd0, 2'b01, 2'd0, 1'b0, 1'b0, 6'd1, 5'd0));
        csr_write(port_reg(0, 12'h00C), 32'd8);
        csr_write(port_reg(0, 12'h000), 32'h1);
        wait_port_done(0);
        csr_read(port_reg(0, 12'h0B4), lat_min_hit);

        gen_hbm_mc[0].u_mc.clear_stats_and_banks();
        // +32 KiB (0x8000 = RA0) stride, max_outstanding=1 -> same bank set 0, different RA every time!
        csr_write(port_reg(0, 12'h024), 32'h0000_8000);
        csr_write(port_reg(0, 12'h00C), 32'd8);
        csr_write(port_reg(0, 12'h000), 32'h1);
        wait_port_done(0);
        csr_read(port_reg(0, 12'h0B8), lat_min_miss); // max latency = Row Conflict bursts (bursts 1..7)
        $display("[PASS] Test 1a: Responder Timing Model -> Page Hit RD Lat = %0d cyc, Row Conflict RD Lat = %0d cyc (+%0d cyc)",
                 lat_min_hit, lat_min_miss, lat_min_miss - lat_min_hit);
        if ((lat_min_miss - lat_min_hit) != 20) begin
            $fatal(1, "Expected +20 cycle Row Conflict delta, got %0d vs %0d", lat_min_hit, lat_min_miss);
        end

        // ---------------------------------------------------------------------
        // TEST 1b: Full 32x32 Tile XOR Bank-Swizzled Write + Transposed Readback PRBS Integrity
        //   Write 1,024 tiles (4 MiB = 131,072 beats = 1024x1024 frame!) or 64 tiles (256 KiB)
        //   Let's run full 32x32 = 1,024 tiles? Wait: 1,024 * 128 = 131,072 cycles (~0.2s in xsim!).
        //   Let's run full 32x32 = 1,024 tiles (complete 4 MiB 2D-FFT frame!) so both row-order
        //   write AND full 32x32 transposed column-order readback (xor_rd_transpose=1) are 100% tested!
        // ---------------------------------------------------------------------
        gen_hbm_mc[0].u_mc.clear_stats_and_banks();
        csr_write64(port_reg(0, 12'h010), 64'h0000_0040_0100_0000);
        csr_write64(port_reg(0, 12'h018), 64'h0000_0040_0100_0000);
        csr_write(port_reg(0, 12'h02C), 32'd0); // period=0 (100% stress)
        csr_write(port_reg(0, 12'h030), 32'd0); // stagger=0
        csr_write(port_reg(0, 12'h034), 32'h2D_FF7001);
        // Write 1,024 tiles in row-strip order (addr_mode=1: XOR Bank-Swizzled)
        csr_write(port_reg(0, 12'h008), pack_cfg(8'd127, 2'b10, 2'd1, 1'b1, 1'b0, 6'd16, 5'd3));
        csr_write(port_reg(0, 12'h00C), 32'd1024);
        csr_write(port_reg(0, 12'h000), 32'h1);
        wait_port_done(0, 200000);

        // Read back all 1,024 tiles in TRANSPOSED column-strip order (xor_rd_transpose=1)!
        csr_write(port_reg(0, 12'h008), pack_cfg(8'd127, 2'b01, 2'd1, 1'b1, 1'b1, 6'd16, 5'd3));
        csr_write(port_reg(0, 12'h00C), 32'd1024);
        csr_write(port_reg(0, 12'h000), 32'h1);
        wait_port_done(0, 200000);

        csr_read(port_reg(0, 12'h0C4), err_cnt);
        if (err_cnt !== 32'd0) begin
            $fatal(1, "PRBS error detected on 4 MiB XOR transposed readback: err_cnt=%0d", err_cnt);
        end
        $display("[PASS] Test 1b: 4 MiB (1,024 x 4KiB tiles = 131,072 beats) XOR Write + Transposed Readback PRBS prbs_err_cnt == 0!");

        // Negative self-check: flip 1 bit in HBM responder memory and verify prbs_err_cnt == 1
        gen_hbm_mc[0].u_mc.mem[64'h0000_0040_0100_0000 >> 5] ^= 256'h1;
        csr_write(port_reg(0, 12'h00C), 32'd4);
        csr_write(port_reg(0, 12'h000), 32'h1);
        wait_port_done(0);
        csr_read(port_reg(0, 12'h0C4), err_cnt);
        if (err_cnt !== 32'd1) begin
            $fatal(1, "PRBS error self-check failed: expected 1, got %0d", err_cnt);
        end
        $display("[PASS] Test 1c: PRBS Checker single-bit fault injection detected accurately (prbs_err_cnt == 1).");

        // ---------------------------------------------------------------------
        // TEST 2: Standard 2D-FFT Tile Write (+128 KiB stride, x=0..31, y=0)
        //      vs XOR Bank-Swizzled Tile Write (addr_mode=1, x=0..31, y=0)
        // ---------------------------------------------------------------------
        // (A) Standard +128 KiB stride (addr_mode=0, nx=32, ny=1, stride_x=0x20000, stride_y=0x1000)
        gen_hbm_mc[0].u_mc.clear_stats_and_banks();
        csr_write64(port_reg(0, 12'h010), 64'h0000_0040_0200_0000);
        csr_write(port_reg(0, 12'h020), {16'd1, 16'd32}); // ny=1, nx=32
        csr_write(port_reg(0, 12'h024), 32'h0002_0000);   // +128 KiB stride -> fixed bank set 0!
        csr_write(port_reg(0, 12'h028), 32'h0000_1000);
        csr_write(port_reg(0, 12'h008), pack_cfg(8'd127, 2'b10, 2'd0, 1'b0, 1'b0, 6'd8, 5'd0));
        csr_write(port_reg(0, 12'h00C), 32'd64);          // 64 bursts (2 row-strips of 32 tiles)
        csr_write(port_reg(0, 12'h000), 32'h1);
        wait_port_done(0);

        csr_read64(port_reg(0, 12'h080), cyc_std);
        csr_read64(port_reg(0, 12'h088), beats_std);
        csr_read(port_reg(0, 12'h09C),   w_stall_std);
        csr_read(port_reg(0, 12'h0A8),   lat_max_std);
        csr_read64(port_reg(0, 12'h0AC), lat_sum_std);
        csr_read(port_reg(0, 12'h0C8),   fifo_std);
        bw_std_gbs = (real'(beats_std) * 32.0 * 0.4) / real'(cyc_std);

        $display("  [Std +128KiB] BankMask=0x%02x (1/8 banks!) RowConflicts=%0d/%0d | Cyc=%0d | BW=%0.2f GB/s | W_Stall=%0d | AvgLat=%0.1f MaxLat=%0d | SimFIFO_Max=%0d",
                 gen_hbm_mc[0].u_mc.stat_wr_bank_mask,
                 gen_hbm_mc[0].u_mc.stat_wr_row_conflicts,
                 gen_hbm_mc[0].u_mc.stat_wr_row_conflicts + gen_hbm_mc[0].u_mc.stat_wr_page_hits,
                 cyc_std, bw_std_gbs, w_stall_std, real'(lat_sum_std)/64.0, lat_max_std, fifo_std);

        if (gen_hbm_mc[0].u_mc.stat_wr_bank_mask !== 8'h01) begin
            $fatal(1, "Expected +128KiB stride on y=0 to hit only bank set 0, got mask 0x%02x",
                   gen_hbm_mc[0].u_mc.stat_wr_bank_mask);
        end
        if (gen_hbm_mc[0].u_mc.stat_wr_row_conflicts < 62) begin
            $fatal(1, "Expected >=62/64 Row Conflicts on +128KiB stride, got %0d",
                   gen_hbm_mc[0].u_mc.stat_wr_row_conflicts);
        end

        // (B) XOR Bank-Swizzled (addr_mode=1, 32x32 tile map, 64 bursts = y=0..1, x=0..31)
        gen_hbm_mc[0].u_mc.clear_stats_and_banks();
        csr_write64(port_reg(0, 12'h010), 64'h0000_0040_0300_0000);
        csr_write(port_reg(0, 12'h008), pack_cfg(8'd127, 2'b10, 2'd1, 1'b0, 1'b0, 6'd8, 5'd0));
        csr_write(port_reg(0, 12'h00C), 32'd64);
        csr_write(port_reg(0, 12'h000), 32'h1);
        wait_port_done(0);

        csr_read64(port_reg(0, 12'h080), cyc_xor);
        csr_read64(port_reg(0, 12'h088), beats_xor);
        csr_read(port_reg(0, 12'h09C),   w_stall_xor);
        csr_read(port_reg(0, 12'h0A8),   lat_max_xor);
        csr_read64(port_reg(0, 12'h0AC), lat_sum_xor);
        csr_read(port_reg(0, 12'h0C8),   fifo_xor);
        bw_xor_gbs = (real'(beats_xor) * 32.0 * 0.4) / real'(cyc_xor);

        $display("  [XOR Swizzle] BankMask=0x%02x (8/8 banks!) HiddenRowChanges=%0d | Cyc=%0d | BW=%0.2f GB/s | W_Stall=%0d | AvgLat=%0.1f MaxLat=%0d | SimFIFO_Max=%0d",
                 gen_hbm_mc[0].u_mc.stat_wr_bank_mask,
                 gen_hbm_mc[0].u_mc.stat_wr_row_conflicts,
                 cyc_xor, bw_xor_gbs, w_stall_xor, real'(lat_sum_xor)/64.0, lat_max_xor, fifo_xor);

        if (gen_hbm_mc[0].u_mc.stat_wr_bank_mask !== 8'hFF) begin
            $fatal(1, "Expected XOR mode to sweep all 8 bank sets (0xFF), got 0x%02x",
                   gen_hbm_mc[0].u_mc.stat_wr_bank_mask);
        end
        if (!(bw_xor_gbs > bw_std_gbs) || !(w_stall_xor < w_stall_std)) begin
            $fatal(1, "XOR swizzling did not outperform +128KiB bank conflict mode!");
        end
        $display("[PASS] Test 2: XOR Bank-Swizzling improved Write BW from %0.2f -> %0.2f GB/s and cut W_Stall from %0d -> %0d cyc!",
                 bw_std_gbs, bw_xor_gbs, w_stall_std, w_stall_xor);

        // ---------------------------------------------------------------------
        // TEST 3: Same-PC R+W (PC0 shared) vs Split PC0(Write) / PC1(Read)
        // ---------------------------------------------------------------------
        // (A) Same-PC Simultaneous Read + Write (both on PC0: Bit[30] = 0)
        gen_hbm_mc[0].u_mc.clear_stats_and_banks();
        csr_write64(port_reg(0, 12'h010), 64'h0000_0040_0400_0000); // PC0
        csr_write64(port_reg(0, 12'h018), 64'h0000_0040_0800_0000); // PC0
        csr_write(port_reg(0, 12'h008), pack_cfg(8'd127, 2'b11, 2'd1, 1'b0, 1'b0, 6'd8, 5'd0));
        csr_write(port_reg(0, 12'h00C), 32'd32);
        csr_write(port_reg(0, 12'h000), 32'h1);
        wait_port_done(0);
        csr_read64(port_reg(0, 12'h080), cyc_same_pc);
        csr_read64(port_reg(0, 12'h088), wr_b_same);
        csr_read64(port_reg(0, 12'h090), rd_b_same);
        bw_same_tot = (real'(wr_b_same + rd_b_same) * 32.0 * 0.4) / real'(cyc_same_pc);

        // (B) Split PC0 (Write: 0x40_0400_0000) / PC1 (Read: 0x40_4400_0000, Bit[30] = 1)
        gen_hbm_mc[0].u_mc.clear_stats_and_banks();
        csr_write64(port_reg(0, 12'h010), 64'h0000_0040_0400_0000); // PC0
        csr_write64(port_reg(0, 12'h018), 64'h0000_0040_4400_0000); // PC1
        csr_write(port_reg(0, 12'h008), pack_cfg(8'd127, 2'b11, 2'd1, 1'b0, 1'b0, 6'd8, 5'd0));
        csr_write(port_reg(0, 12'h00C), 32'd32);
        csr_write(port_reg(0, 12'h000), 32'h1);
        wait_port_done(0);
        csr_read64(port_reg(0, 12'h080), cyc_split_pc);
        csr_read64(port_reg(0, 12'h088), wr_b_split);
        csr_read64(port_reg(0, 12'h090), rd_b_split);
        bw_split_tot = (real'(wr_b_split + rd_b_split) * 32.0 * 0.4) / real'(cyc_split_pc);

        $display("[PASS] Test 3: Duplex PC Comparison -> Same-PC R+W = %0.2f GB/s (%0d cyc) vs Split PC0/PC1 R+W = %0.2f GB/s (%0d cyc)!",
                 bw_same_tot, cyc_same_pc, bw_split_tot, cyc_split_pc);
        if (!(bw_split_tot > 1.7 * bw_same_tot)) begin
            $fatal(1, "Split PC0/PC1 did not achieve expected duplex speedup over Same-PC!");
        end

        // ---------------------------------------------------------------------
        // TEST 4: Simultaneous 6-Port Multi-MC Execution via Global start_all
        //   First preload 32 XOR tiles into PC1 on all 6 MCs, then run simultaneous
        //   PC0(Write) + PC1(Read with PRBS check ON!) across all 6 ports via start_all!
        // ---------------------------------------------------------------------
        for (int p = 0; p < NUM_PORTS; p++) begin
            logic [63:0] pc0_base, pc1_base;
            pc0_base = 64'h0000_0040_0000_0000 + (64'(p) << 31);
            pc1_base = 64'h0000_0040_4000_0000 + (64'(p) << 31);
            csr_write64(port_reg(p, 12'h010), pc1_base); // Preload PC1 for Read PRBS check
            csr_write64(port_reg(p, 12'h018), pc1_base);
            csr_write(port_reg(p, 12'h030), 32'd0);
            csr_write(port_reg(p, 12'h034), 32'h55AA_1000 + p);
            csr_write(port_reg(p, 12'h008), pack_cfg(8'd127, 2'b10, 2'd1, 1'b1, 1'b0, 6'd16, p[4:0]));
            csr_write(port_reg(p, 12'h00C), 32'd32);
        end
        csr_write(16'h000C, 32'h0000_003F); // Enable all 6 ports
        csr_write(16'h0008, 32'h0000_0001); // Synchronized start_all!
        do begin
            csr_read(16'h0010, r32);
        end while (r32[16] != 1'b1);

        // Now run simultaneous Full-Duplex PC0(Write) + PC1(Read+PRBS check) across all 6 MCs with 8-cycle stagger
        for (int p = 0; p < NUM_PORTS; p++) begin
            logic [63:0] pc0_base, pc1_base;
            pc0_base = 64'h0000_0040_0000_0000 + (64'(p) << 31);
            pc1_base = 64'h0000_0040_4000_0000 + (64'(p) << 31);
            csr_write64(port_reg(p, 12'h010), pc0_base); // Write to PC0
            csr_write64(port_reg(p, 12'h018), pc1_base); // Read from PC1
            csr_write(port_reg(p, 12'h030), p * 8);      // Phase stagger 8 clocks/port
            csr_write(port_reg(p, 12'h008), pack_cfg(8'd127, 2'b11, 2'd1, 1'b1, 1'b0, 6'd16, p[4:0]));
            csr_write(port_reg(p, 12'h00C), 32'd32);
        end
        csr_write(16'h0008, 32'h0000_0001); // Synchronized start_all!
        do begin
            csr_read(16'h0010, r32);
        end while (r32[16] != 1'b1);

        if (r32[23:18] !== 6'b000000) begin
            $fatal(1, "Multi-port error flag asserted: GBL_STATUS=0x%08x", r32);
        end
        csr_read64(16'h0014, gbl_cyc);
        bw_6p_tot = (real'(6 * 2 * 32 * 128) * 32.0 * 0.4) / real'(gbl_cyc);
        $display("[PASS] Test 4: Simultaneous 6-Port start_all R+W + PRBS Check -> GBL_ELAPSED=%0d cyc, Aggregate BW = %0.2f GB/s, Errors=0!",
                 gbl_cyc, bw_6p_tot);

        $display("========================================================================");
        $display(" ALL xsim VERIFICATION TESTS PASSED SUCCESSFULLY!");
        $display("========================================================================");
        $finish;
    end

endmodule
