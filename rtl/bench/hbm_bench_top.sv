`timescale 1ns / 1ps
`default_nettype none

// =============================================================================
// Multi-Port HBM2e Benchmark Top (6 Independent TG Engines + Global Sync Trigger)
// Single 64 KiB AXI4-Lite CSR Aperture:
//   0x0000 .. 0x0FFF : Global Control / Status / Synchronized start_all
//   0x1000 .. 0x6FFF : Port 0..5 hbm_bench_tg CSRs (4 KiB per port)
// =============================================================================
module hbm_bench_top #(
    parameter int NUM_PORTS      = 6,
    parameter int AXI_ADDR_WIDTH = 64,
    parameter int AXI_DATA_WIDTH = 256,
    parameter int AXI_ID_WIDTH   = 4,
    parameter int CSR_ADDR_WIDTH = 16
) (
    input  wire                                  aclk,
    input  wire                                  aresetn,

    // AXI4-Lite 32-bit Control Slave (64 KiB aperture)
    input  wire  [CSR_ADDR_WIDTH-1:0]            s_axi_ctrl_awaddr,
    input  wire  [2:0]                           s_axi_ctrl_awprot,
    input  wire                                  s_axi_ctrl_awvalid,
    output logic                                 s_axi_ctrl_awready,
    input  wire  [31:0]                          s_axi_ctrl_wdata,
    input  wire  [3:0]                           s_axi_ctrl_wstrb,
    input  wire                                  s_axi_ctrl_wvalid,
    output logic                                 s_axi_ctrl_wready,
    output wire  [1:0]                           s_axi_ctrl_bresp,
    output logic                                 s_axi_ctrl_bvalid,
    input  wire                                  s_axi_ctrl_bready,
    input  wire  [CSR_ADDR_WIDTH-1:0]            s_axi_ctrl_araddr,
    input  wire  [2:0]                           s_axi_ctrl_arprot,
    input  wire                                  s_axi_ctrl_arvalid,
    output logic                                 s_axi_ctrl_arready,
    output logic [31:0]                          s_axi_ctrl_rdata,
    output wire  [1:0]                           s_axi_ctrl_rresp,
    output logic                                 s_axi_ctrl_rvalid,
    input  wire                                  s_axi_ctrl_rready,

    // Packed Multi-Port AXI4 Masters (NUM_PORTS x 256-bit)
    output wire  [NUM_PORTS*AXI_ID_WIDTH-1:0]    m_axi_awid,
    output wire  [NUM_PORTS*AXI_ADDR_WIDTH-1:0]  m_axi_awaddr,
    output wire  [NUM_PORTS*8-1:0]               m_axi_awlen,
    output wire  [NUM_PORTS*3-1:0]               m_axi_awsize,
    output wire  [NUM_PORTS*2-1:0]               m_axi_awburst,
    output wire  [NUM_PORTS-1:0]                 m_axi_awlock,
    output wire  [NUM_PORTS*4-1:0]               m_axi_awcache,
    output wire  [NUM_PORTS*3-1:0]               m_axi_awprot,
    output wire  [NUM_PORTS*4-1:0]               m_axi_awqos,
    output wire  [NUM_PORTS*4-1:0]               m_axi_awregion,
    output wire  [NUM_PORTS-1:0]                 m_axi_awvalid,
    input  wire  [NUM_PORTS-1:0]                 m_axi_awready,

    output wire  [NUM_PORTS*AXI_DATA_WIDTH-1:0]  m_axi_wdata,
    output wire  [NUM_PORTS*(AXI_DATA_WIDTH/8)-1:0] m_axi_wstrb,
    output wire  [NUM_PORTS-1:0]                 m_axi_wlast,
    output wire  [NUM_PORTS-1:0]                 m_axi_wvalid,
    input  wire  [NUM_PORTS-1:0]                 m_axi_wready,

    input  wire  [NUM_PORTS*AXI_ID_WIDTH-1:0]    m_axi_bid,
    input  wire  [NUM_PORTS*2-1:0]               m_axi_bresp,
    input  wire  [NUM_PORTS-1:0]                 m_axi_bvalid,
    output wire  [NUM_PORTS-1:0]                 m_axi_bready,

    output wire  [NUM_PORTS*AXI_ID_WIDTH-1:0]    m_axi_arid,
    output wire  [NUM_PORTS*AXI_ADDR_WIDTH-1:0]  m_axi_araddr,
    output wire  [NUM_PORTS*8-1:0]               m_axi_arlen,
    output wire  [NUM_PORTS*3-1:0]               m_axi_arsize,
    output wire  [NUM_PORTS*2-1:0]               m_axi_arburst,
    output wire  [NUM_PORTS-1:0]                 m_axi_arlock,
    output wire  [NUM_PORTS*4-1:0]               m_axi_arcache,
    output wire  [NUM_PORTS*3-1:0]               m_axi_arprot,
    output wire  [NUM_PORTS*4-1:0]               m_axi_arqos,
    output wire  [NUM_PORTS*4-1:0]               m_axi_arregion,
    output wire  [NUM_PORTS-1:0]                 m_axi_arvalid,
    input  wire  [NUM_PORTS-1:0]                 m_axi_arready,

    input  wire  [NUM_PORTS*AXI_ID_WIDTH-1:0]    m_axi_rid,
    input  wire  [NUM_PORTS*AXI_DATA_WIDTH-1:0]  m_axi_rdata,
    input  wire  [NUM_PORTS*2-1:0]               m_axi_rresp,
    input  wire  [NUM_PORTS-1:0]                 m_axi_rlast,
    input  wire  [NUM_PORTS-1:0]                 m_axi_rvalid,
    output wire  [NUM_PORTS-1:0]                 m_axi_rready
);

    assign s_axi_ctrl_bresp = 2'b00;
    assign s_axi_ctrl_rresp = 2'b00;

    // -------------------------------------------------------------------------
    // Clean AXI4-Lite Slave Frontend (Handles simultaneous or split AW/W)
    // -------------------------------------------------------------------------
    logic                       aw_latched;
    logic [CSR_ADDR_WIDTH-1:0]  aw_addr_q;
    logic                       w_latched;
    logic [31:0]                w_data_q;
    logic [3:0]                 w_strb_q;

    logic                       bus_wr_pulse;
    logic                       wr_commit_d1, wr_commit_d2;
    logic [CSR_ADDR_WIDTH-1:0]  bus_wr_addr;
    logic [31:0]                bus_wr_data;
    logic [3:0]                 bus_wr_strb;

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            s_axi_ctrl_awready <= 1'b0;
            s_axi_ctrl_wready  <= 1'b0;
            s_axi_ctrl_bvalid  <= 1'b0;
            aw_latched         <= 1'b0;
            aw_addr_q          <= '0;
            w_latched          <= 1'b0;
            w_data_q           <= '0;
            w_strb_q           <= '0;
            bus_wr_pulse       <= 1'b0;
            wr_commit_d1       <= 1'b0;
            wr_commit_d2       <= 1'b0;
            bus_wr_addr        <= '0;
            bus_wr_data        <= '0;
            bus_wr_strb        <= '0;
        end else begin
            bus_wr_pulse       <= 1'b0;
            wr_commit_d1       <= bus_wr_pulse;
            wr_commit_d2       <= wr_commit_d1;

            s_axi_ctrl_awready <= !aw_latched && !bus_wr_pulse && !wr_commit_d1 && !wr_commit_d2 &&
                                  !s_axi_ctrl_bvalid && s_axi_ctrl_awvalid && !s_axi_ctrl_awready;
            s_axi_ctrl_wready  <= !w_latched  && !bus_wr_pulse && !wr_commit_d1 && !wr_commit_d2 &&
                                  !s_axi_ctrl_bvalid && s_axi_ctrl_wvalid  && !s_axi_ctrl_wready;

            if (s_axi_ctrl_awvalid && s_axi_ctrl_awready) begin
                aw_latched <= 1'b1;
                aw_addr_q  <= s_axi_ctrl_awaddr;
            end
            if (s_axi_ctrl_wvalid && s_axi_ctrl_wready) begin
                w_latched <= 1'b1;
                w_data_q  <= s_axi_ctrl_wdata;
                w_strb_q  <= s_axi_ctrl_wstrb;
            end

            if (aw_latched && w_latched && !bus_wr_pulse && !wr_commit_d1 && !wr_commit_d2 && !s_axi_ctrl_bvalid) begin
                bus_wr_pulse <= 1'b1;
                bus_wr_addr  <= aw_addr_q;
                bus_wr_data  <= w_data_q;
                bus_wr_strb  <= w_strb_q;
                aw_latched   <= 1'b0;
                w_latched    <= 1'b0;
            end

            if (wr_commit_d2) begin
                s_axi_ctrl_bvalid <= 1'b1;
            end else if (s_axi_ctrl_bvalid && s_axi_ctrl_bready) begin
                s_axi_ctrl_bvalid <= 1'b0;
            end
        end
    end

    // Four-stage pipelined AXI4-Lite Read (matches SLR0->SLR1->SLR0 register slices @ 400 MHz)
    logic                       rd_req_d1, rd_req_d2, rd_req_d3;
    logic [3:0]                 rd_blk_sel_d1, rd_blk_sel_d2, rd_blk_sel_d3;
    logic [31:0]                gbl_rd_data_d1, gbl_rd_data_d2, gbl_rd_data_d3;
    logic [31:0]                port_rd_data    [0:NUM_PORTS-1];
    logic [31:0]                port_rd_data_q  [0:NUM_PORTS-1];

    wire                        bus_rd_en   = s_axi_ctrl_arvalid && s_axi_ctrl_arready;
    wire [CSR_ADDR_WIDTH-1:0]   bus_rd_addr = s_axi_ctrl_araddr;

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            s_axi_ctrl_arready <= 1'b0;
            s_axi_ctrl_rvalid  <= 1'b0;
            s_axi_ctrl_rdata   <= 32'd0;
            rd_req_d1          <= 1'b0;
            rd_req_d2          <= 1'b0;
            rd_req_d3          <= 1'b0;
            rd_blk_sel_d1      <= 4'd0;
            rd_blk_sel_d2      <= 4'd0;
            rd_blk_sel_d3      <= 4'd0;
            gbl_rd_data_d2     <= 32'd0;
            gbl_rd_data_d3     <= 32'd0;
        end else begin
            s_axi_ctrl_arready <= !s_axi_ctrl_rvalid && !rd_req_d1 && !rd_req_d2 && !rd_req_d3 &&
                                  s_axi_ctrl_arvalid && !s_axi_ctrl_awvalid && !s_axi_ctrl_arready;
            rd_req_d1          <= bus_rd_en;
            rd_req_d2          <= rd_req_d1;
            rd_req_d3          <= rd_req_d2;
            gbl_rd_data_d2     <= gbl_rd_data_d1;
            gbl_rd_data_d3     <= gbl_rd_data_d2;
            if (bus_rd_en) begin
                rd_blk_sel_d1 <= bus_rd_addr[15:12];
            end
            rd_blk_sel_d2 <= rd_blk_sel_d1;
            rd_blk_sel_d3 <= rd_blk_sel_d2;

            if (rd_req_d3) begin
                s_axi_ctrl_rvalid <= 1'b1;
                if (rd_blk_sel_d3 == 4'd0) begin
                    s_axi_ctrl_rdata <= gbl_rd_data_d3;
                end else if ((rd_blk_sel_d3 >= 4'd1) && (rd_blk_sel_d3 <= NUM_PORTS[3:0])) begin
                    s_axi_ctrl_rdata <= port_rd_data_q[rd_blk_sel_d3 - 4'd1];
                end else begin
                    s_axi_ctrl_rdata <= 32'hDEAD_C0DE;
                end
            end else if (s_axi_ctrl_rvalid && s_axi_ctrl_rready) begin
                s_axi_ctrl_rvalid <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Global Synchronized Control & Multi-Port Elapsed Timer (0x0000 .. 0x0FFF)
    // -------------------------------------------------------------------------
    logic                  gbl_start_all_pulse;
    logic                  gbl_soft_rst_pulse;
    logic [NUM_PORTS-1:0]  gbl_port_mask;
    logic [31:0]           gbl_scratch;
    logic                  gbl_measuring;
    logic [2:0]            gbl_start_holdoff;
    logic [63:0]           gbl_elapsed_cycles;

    wire [NUM_PORTS-1:0]   port_busy;
    wire [NUM_PORTS-1:0]   port_done;
    wire [NUM_PORTS-1:0]   port_err;

    wire all_masked_done = &((port_done | ~gbl_port_mask));
    wire any_port_busy   = |port_busy;

    wire [31:0] wr_mask32 = {
        {8{bus_wr_strb[3]}},
        {8{bus_wr_strb[2]}},
        {8{bus_wr_strb[1]}},
        {8{bus_wr_strb[0]}}
    };

    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            gbl_start_all_pulse <= 1'b0;
            gbl_soft_rst_pulse  <= 1'b0;
            gbl_port_mask       <= {NUM_PORTS{1'b1}};
            gbl_scratch         <= 32'h2026_1127;
            gbl_measuring       <= 1'b0;
            gbl_start_holdoff   <= 3'd0;
            gbl_elapsed_cycles  <= 64'd0;
            gbl_rd_data_d1      <= 32'd0;
        end else begin
            gbl_start_all_pulse <= 1'b0;
            gbl_soft_rst_pulse  <= 1'b0;

            if (bus_wr_pulse && (bus_wr_addr[15:12] == 4'd0)) begin
                case (bus_wr_addr[11:2])
                    10'h002: begin
                        if (bus_wr_strb[0] && bus_wr_data[0]) gbl_start_all_pulse <= 1'b1;
                        if (bus_wr_strb[0] && bus_wr_data[1]) gbl_soft_rst_pulse  <= 1'b1;
                    end
                    10'h003: gbl_port_mask <= (gbl_port_mask & ~wr_mask32[NUM_PORTS-1:0]) |
                                              (bus_wr_data[NUM_PORTS-1:0] & wr_mask32[NUM_PORTS-1:0]);
                    10'h007: gbl_scratch   <= (gbl_scratch & ~wr_mask32) | (bus_wr_data & wr_mask32);
                    default: ;
                endcase
            end

            if (gbl_soft_rst_pulse) begin
                gbl_measuring      <= 1'b0;
                gbl_start_holdoff  <= 3'd0;
                gbl_elapsed_cycles <= 64'd0;
            end else if (gbl_start_all_pulse) begin
                gbl_measuring      <= (gbl_port_mask != '0);
                gbl_start_holdoff  <= 3'd4;
                gbl_elapsed_cycles <= 64'd0;
            end else if (gbl_measuring) begin
                if (gbl_start_holdoff != 3'd0) begin
                    gbl_start_holdoff  <= gbl_start_holdoff - 3'd1;
                    gbl_elapsed_cycles <= gbl_elapsed_cycles + 64'd1;
                end else if (all_masked_done && !any_port_busy) begin
                    gbl_measuring <= 1'b0;
                end else begin
                    gbl_elapsed_cycles <= gbl_elapsed_cycles + 64'd1;
                end
            end

            if (bus_rd_en && (bus_rd_addr[15:12] == 4'd0)) begin
                case (bus_rd_addr[11:2])
                    10'h000: gbl_rd_data_d1 <= 32'h4842_4D31; // "HBM1"
                    10'h001: gbl_rd_data_d1 <= {16'd400, 8'd0, NUM_PORTS[7:0]};
                    10'h002: gbl_rd_data_d1 <= 32'd0;
                    10'h003: gbl_rd_data_d1 <= {{(32-NUM_PORTS){1'b0}}, gbl_port_mask};
                    10'h004: gbl_rd_data_d1 <= {
                        8'd0,
                        {{(6-NUM_PORTS){1'b0}}, port_err},
                        any_port_busy,
                        (all_masked_done && !gbl_measuring),
                        2'b00,
                        {{(6-NUM_PORTS){1'b0}}, port_busy},
                        2'b00,
                        {{(6-NUM_PORTS){1'b0}}, port_done}
                    };
                    10'h005: gbl_rd_data_d1 <= gbl_elapsed_cycles[31:0];
                    10'h006: gbl_rd_data_d1 <= gbl_elapsed_cycles[63:32];
                    10'h007: gbl_rd_data_d1 <= gbl_scratch;
                    default: gbl_rd_data_d1 <= 32'hDEAD_BEEF;
                endcase
            end
        end
    end

    // -------------------------------------------------------------------------
    // Instantiate NUM_PORTS Independent hbm_bench_tg Engines
    // Default HBM Base per Port p:
    //   WR -> MC_p PC0 (0x40_0000_0000 + p * 0x8000_0000)
    //   RD -> MC_p PC1 (0x40_4000_0000 + p * 0x8000_0000)
    // -------------------------------------------------------------------------
    genvar p;
    generate
        for (p = 0; p < NUM_PORTS; p++) begin : gen_tg_port
            localparam logic [63:0] PORT_WR_DEFAULT = 64'h0000_0040_0000_0000 + (64'(p) << 31);
            localparam logic [63:0] PORT_RD_DEFAULT = 64'h0000_0040_4000_0000 + (64'(p) << 31);

            // Per-port SLR/placement decoupling registers (SLR0 CIPS <-> SLR1 HBM_NMU)
            (* dont_touch = "true" *) logic        aresetn_p1, aresetn_p2;
            (* shreg_extract = "no" *) logic       sync_start_p;
            (* shreg_extract = "no" *) logic       sync_rst_p;
            (* shreg_extract = "no" *) logic       csr_wr_en_p;
            (* shreg_extract = "no" *) logic [11:0]csr_wr_addr_p;
            (* shreg_extract = "no" *) logic [31:0]csr_wr_data_p;
            (* shreg_extract = "no" *) logic [3:0] csr_wr_strb_p;
            (* shreg_extract = "no" *) logic       csr_rd_en_p;
            (* shreg_extract = "no" *) logic [11:0]csr_rd_addr_p;
            logic                                  raw_busy, raw_done, raw_err;
            (* shreg_extract = "no" *) logic       busy_p, done_p, err_p;

            always_ff @(posedge aclk) begin
                aresetn_p1       <= aresetn;
                aresetn_p2       <= aresetn_p1;
                sync_start_p     <= gbl_start_all_pulse && gbl_port_mask[p];
                sync_rst_p       <= gbl_soft_rst_pulse;
                csr_wr_en_p      <= bus_wr_pulse && (bus_wr_addr[15:12] == (p[3:0] + 4'd1));
                csr_wr_addr_p    <= bus_wr_addr[11:0];
                csr_wr_data_p    <= bus_wr_data;
                csr_wr_strb_p    <= bus_wr_strb;
                csr_rd_en_p      <= bus_rd_en && (bus_rd_addr[15:12] == (p[3:0] + 4'd1));
                csr_rd_addr_p    <= bus_rd_addr[11:0];
                port_rd_data_q[p]<= port_rd_data[p];
                busy_p           <= raw_busy;
                done_p           <= raw_done;
                err_p            <= raw_err;
            end

            assign port_busy[p] = busy_p;
            assign port_done[p] = done_p;
            assign port_err[p]  = err_p;

            hbm_bench_tg #(
                .PORT_IDX        (p),
                .AXI_ADDR_WIDTH  (AXI_ADDR_WIDTH),
                .AXI_DATA_WIDTH  (AXI_DATA_WIDTH),
                .AXI_ID_WIDTH    (AXI_ID_WIDTH),
                .DEFAULT_WR_BASE (PORT_WR_DEFAULT),
                .DEFAULT_RD_BASE (PORT_RD_DEFAULT)
            ) u_tg (
                .aclk             (aclk),
                .aresetn          (aresetn_p2),
                .sync_start_pulse (sync_start_p),
                .sync_soft_rst    (sync_rst_p),
                .tg_busy          (raw_busy),
                .tg_done          (raw_done),
                .tg_err_nonzero   (raw_err),

                .csr_wr_en        (csr_wr_en_p),
                .csr_wr_addr      (csr_wr_addr_p),
                .csr_wr_data      (csr_wr_data_p),
                .csr_wr_strb      (csr_wr_strb_p),
                .csr_rd_en        (csr_rd_en_p),
                .csr_rd_addr      (csr_rd_addr_p),
                .csr_rd_data      (port_rd_data[p]),

                .m_axi_awid       (m_axi_awid    [p*AXI_ID_WIDTH   +: AXI_ID_WIDTH]),
                .m_axi_awaddr     (m_axi_awaddr  [p*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH]),
                .m_axi_awlen      (m_axi_awlen   [p*8              +: 8]),
                .m_axi_awsize     (m_axi_awsize  [p*3              +: 3]),
                .m_axi_awburst    (m_axi_awburst [p*2              +: 2]),
                .m_axi_awlock     (m_axi_awlock  [p]),
                .m_axi_awcache    (m_axi_awcache [p*4              +: 4]),
                .m_axi_awprot     (m_axi_awprot  [p*3              +: 3]),
                .m_axi_awqos      (m_axi_awqos   [p*4              +: 4]),
                .m_axi_awregion   (m_axi_awregion[p*4              +: 4]),
                .m_axi_awvalid    (m_axi_awvalid [p]),
                .m_axi_awready    (m_axi_awready [p]),

                .m_axi_wdata      (m_axi_wdata   [p*AXI_DATA_WIDTH     +: AXI_DATA_WIDTH]),
                .m_axi_wstrb      (m_axi_wstrb   [p*(AXI_DATA_WIDTH/8) +: (AXI_DATA_WIDTH/8)]),
                .m_axi_wlast      (m_axi_wlast   [p]),
                .m_axi_wvalid     (m_axi_wvalid  [p]),
                .m_axi_wready     (m_axi_wready  [p]),

                .m_axi_bid        (m_axi_bid     [p*AXI_ID_WIDTH   +: AXI_ID_WIDTH]),
                .m_axi_bresp      (m_axi_bresp   [p*2              +: 2]),
                .m_axi_bvalid     (m_axi_bvalid  [p]),
                .m_axi_bready     (m_axi_bready  [p]),

                .m_axi_arid       (m_axi_arid    [p*AXI_ID_WIDTH   +: AXI_ID_WIDTH]),
                .m_axi_araddr     (m_axi_araddr  [p*AXI_ADDR_WIDTH +: AXI_ADDR_WIDTH]),
                .m_axi_arlen      (m_axi_arlen   [p*8              +: 8]),
                .m_axi_arsize     (m_axi_arsize  [p*3              +: 3]),
                .m_axi_arburst    (m_axi_arburst [p*2              +: 2]),
                .m_axi_arlock     (m_axi_arlock  [p]),
                .m_axi_arcache    (m_axi_arcache [p*4              +: 4]),
                .m_axi_arprot     (m_axi_arprot  [p*3              +: 3]),
                .m_axi_arqos      (m_axi_arqos   [p*4              +: 4]),
                .m_axi_arregion   (m_axi_arregion[p*4              +: 4]),
                .m_axi_arvalid    (m_axi_arvalid [p]),
                .m_axi_arready    (m_axi_arready [p]),

                .m_axi_rid        (m_axi_rid     [p*AXI_ID_WIDTH   +: AXI_ID_WIDTH]),
                .m_axi_rdata      (m_axi_rdata   [p*AXI_DATA_WIDTH +: AXI_DATA_WIDTH]),
                .m_axi_rresp      (m_axi_rresp   [p*2              +: 2]),
                .m_axi_rlast      (m_axi_rlast   [p]),
                .m_axi_rvalid     (m_axi_rvalid  [p]),
                .m_axi_rready     (m_axi_rready  [p])
            );
        end
    endgenerate

endmodule

`default_nettype wire
