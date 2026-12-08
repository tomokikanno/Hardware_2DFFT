`timescale 1ns / 1ps

// =============================================================================
// Pure Verilog-2001 Wrapper for Vivado Block Design Module Reference
// Exposes explicit s_axi_ctrl (AXI4-Lite 32b, 64 KiB) and m0_axi..m5_axi
// (AXI4 256b @ 400 MHz, 64b addr, 4b ID) with X_INTERFACE_INFO attributes.
// =============================================================================
module hbm_bench_top_wrapper #(
    parameter AXI_ADDR_WIDTH = 64,
    parameter AXI_DATA_WIDTH = 256,
    parameter AXI_ID_WIDTH   = 4,
    parameter CSR_ADDR_WIDTH = 16
) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi_ctrl:m0_axi:m1_axi:m2_axi:m3_axi:m4_axi:m5_axi, ASSOCIATED_RESET aresetn" *)
    input  wire                        aclk,

    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire                        aresetn,

    // AXI4-Lite 32-bit Control Slave
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl AWADDR" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4LITE, DATA_WIDTH 32, ADDR_WIDTH 16" *)
    input  wire [CSR_ADDR_WIDTH-1:0]   s_axi_ctrl_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl AWPROT" *)
    input  wire [2:0]                  s_axi_ctrl_awprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl AWVALID" *)
    input  wire                        s_axi_ctrl_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl AWREADY" *)
    output wire                        s_axi_ctrl_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl WDATA" *)
    input  wire [31:0]                 s_axi_ctrl_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl WSTRB" *)
    input  wire [3:0]                  s_axi_ctrl_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl WVALID" *)
    input  wire                        s_axi_ctrl_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl WREADY" *)
    output wire                        s_axi_ctrl_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl BRESP" *)
    output wire [1:0]                  s_axi_ctrl_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl BVALID" *)
    output wire                        s_axi_ctrl_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl BREADY" *)
    input  wire                        s_axi_ctrl_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl ARADDR" *)
    input  wire [CSR_ADDR_WIDTH-1:0]   s_axi_ctrl_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl ARPROT" *)
    input  wire [2:0]                  s_axi_ctrl_arprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl ARVALID" *)
    input  wire                        s_axi_ctrl_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl ARREADY" *)
    output wire                        s_axi_ctrl_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl RDATA" *)
    output wire [31:0]                 s_axi_ctrl_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl RRESP" *)
    output wire [1:0]                  s_axi_ctrl_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl RVALID" *)
    output wire                        s_axi_ctrl_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 s_axi_ctrl RREADY" *)
    input  wire                        s_axi_ctrl_rready,

    // Master 0 -> HBM00_AXI (MC0)
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWID" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4, DATA_WIDTH 256, ADDR_WIDTH 64, ID_WIDTH 4, MAX_BURST_LENGTH 256, NUM_READ_OUTSTANDING 32, NUM_WRITE_OUTSTANDING 32" *)
    output wire [AXI_ID_WIDTH-1:0]     m0_axi_awid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m0_axi_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWLEN" *)
    output wire [7:0]                  m0_axi_awlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWSIZE" *)
    output wire [2:0]                  m0_axi_awsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWBURST" *)
    output wire [1:0]                  m0_axi_awburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWLOCK" *)
    output wire                        m0_axi_awlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWCACHE" *)
    output wire [3:0]                  m0_axi_awcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWPROT" *)
    output wire [2:0]                  m0_axi_awprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWQOS" *)
    output wire [3:0]                  m0_axi_awqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWREGION" *)
    output wire [3:0]                  m0_axi_awregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWVALID" *)
    output wire                        m0_axi_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi AWREADY" *)
    input  wire                        m0_axi_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi WDATA" *)
    output wire [AXI_DATA_WIDTH-1:0]   m0_axi_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi WSTRB" *)
    output wire [AXI_DATA_WIDTH/8-1:0] m0_axi_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi WLAST" *)
    output wire                        m0_axi_wlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi WVALID" *)
    output wire                        m0_axi_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi WREADY" *)
    input  wire                        m0_axi_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi BID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m0_axi_bid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi BRESP" *)
    input  wire [1:0]                  m0_axi_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi BVALID" *)
    input  wire                        m0_axi_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi BREADY" *)
    output wire                        m0_axi_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARID" *)
    output wire [AXI_ID_WIDTH-1:0]     m0_axi_arid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m0_axi_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARLEN" *)
    output wire [7:0]                  m0_axi_arlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARSIZE" *)
    output wire [2:0]                  m0_axi_arsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARBURST" *)
    output wire [1:0]                  m0_axi_arburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARLOCK" *)
    output wire                        m0_axi_arlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARCACHE" *)
    output wire [3:0]                  m0_axi_arcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARPROT" *)
    output wire [2:0]                  m0_axi_arprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARQOS" *)
    output wire [3:0]                  m0_axi_arqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARREGION" *)
    output wire [3:0]                  m0_axi_arregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARVALID" *)
    output wire                        m0_axi_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi ARREADY" *)
    input  wire                        m0_axi_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi RID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m0_axi_rid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi RDATA" *)
    input  wire [AXI_DATA_WIDTH-1:0]   m0_axi_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi RRESP" *)
    input  wire [1:0]                  m0_axi_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi RLAST" *)
    input  wire                        m0_axi_rlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi RVALID" *)
    input  wire                        m0_axi_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m0_axi RREADY" *)
    output wire                        m0_axi_rready,

    // Master 1 -> HBM01_AXI (MC1)
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWID" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4, DATA_WIDTH 256, ADDR_WIDTH 64, ID_WIDTH 4, MAX_BURST_LENGTH 256, NUM_READ_OUTSTANDING 32, NUM_WRITE_OUTSTANDING 32" *)
    output wire [AXI_ID_WIDTH-1:0]     m1_axi_awid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m1_axi_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWLEN" *)
    output wire [7:0]                  m1_axi_awlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWSIZE" *)
    output wire [2:0]                  m1_axi_awsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWBURST" *)
    output wire [1:0]                  m1_axi_awburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWLOCK" *)
    output wire                        m1_axi_awlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWCACHE" *)
    output wire [3:0]                  m1_axi_awcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWPROT" *)
    output wire [2:0]                  m1_axi_awprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWQOS" *)
    output wire [3:0]                  m1_axi_awqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWREGION" *)
    output wire [3:0]                  m1_axi_awregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWVALID" *)
    output wire                        m1_axi_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi AWREADY" *)
    input  wire                        m1_axi_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi WDATA" *)
    output wire [AXI_DATA_WIDTH-1:0]   m1_axi_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi WSTRB" *)
    output wire [AXI_DATA_WIDTH/8-1:0] m1_axi_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi WLAST" *)
    output wire                        m1_axi_wlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi WVALID" *)
    output wire                        m1_axi_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi WREADY" *)
    input  wire                        m1_axi_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi BID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m1_axi_bid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi BRESP" *)
    input  wire [1:0]                  m1_axi_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi BVALID" *)
    input  wire                        m1_axi_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi BREADY" *)
    output wire                        m1_axi_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARID" *)
    output wire [AXI_ID_WIDTH-1:0]     m1_axi_arid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m1_axi_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARLEN" *)
    output wire [7:0]                  m1_axi_arlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARSIZE" *)
    output wire [2:0]                  m1_axi_arsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARBURST" *)
    output wire [1:0]                  m1_axi_arburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARLOCK" *)
    output wire                        m1_axi_arlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARCACHE" *)
    output wire [3:0]                  m1_axi_arcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARPROT" *)
    output wire [2:0]                  m1_axi_arprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARQOS" *)
    output wire [3:0]                  m1_axi_arqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARREGION" *)
    output wire [3:0]                  m1_axi_arregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARVALID" *)
    output wire                        m1_axi_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi ARREADY" *)
    input  wire                        m1_axi_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi RID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m1_axi_rid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi RDATA" *)
    input  wire [AXI_DATA_WIDTH-1:0]   m1_axi_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi RRESP" *)
    input  wire [1:0]                  m1_axi_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi RLAST" *)
    input  wire                        m1_axi_rlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi RVALID" *)
    input  wire                        m1_axi_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m1_axi RREADY" *)
    output wire                        m1_axi_rready,

    // Master 2 -> HBM02_AXI (MC2)
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWID" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4, DATA_WIDTH 256, ADDR_WIDTH 64, ID_WIDTH 4, MAX_BURST_LENGTH 256, NUM_READ_OUTSTANDING 32, NUM_WRITE_OUTSTANDING 32" *)
    output wire [AXI_ID_WIDTH-1:0]     m2_axi_awid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m2_axi_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWLEN" *)
    output wire [7:0]                  m2_axi_awlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWSIZE" *)
    output wire [2:0]                  m2_axi_awsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWBURST" *)
    output wire [1:0]                  m2_axi_awburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWLOCK" *)
    output wire                        m2_axi_awlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWCACHE" *)
    output wire [3:0]                  m2_axi_awcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWPROT" *)
    output wire [2:0]                  m2_axi_awprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWQOS" *)
    output wire [3:0]                  m2_axi_awqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWREGION" *)
    output wire [3:0]                  m2_axi_awregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWVALID" *)
    output wire                        m2_axi_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi AWREADY" *)
    input  wire                        m2_axi_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi WDATA" *)
    output wire [AXI_DATA_WIDTH-1:0]   m2_axi_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi WSTRB" *)
    output wire [AXI_DATA_WIDTH/8-1:0] m2_axi_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi WLAST" *)
    output wire                        m2_axi_wlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi WVALID" *)
    output wire                        m2_axi_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi WREADY" *)
    input  wire                        m2_axi_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi BID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m2_axi_bid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi BRESP" *)
    input  wire [1:0]                  m2_axi_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi BVALID" *)
    input  wire                        m2_axi_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi BREADY" *)
    output wire                        m2_axi_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARID" *)
    output wire [AXI_ID_WIDTH-1:0]     m2_axi_arid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m2_axi_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARLEN" *)
    output wire [7:0]                  m2_axi_arlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARSIZE" *)
    output wire [2:0]                  m2_axi_arsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARBURST" *)
    output wire [1:0]                  m2_axi_arburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARLOCK" *)
    output wire                        m2_axi_arlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARCACHE" *)
    output wire [3:0]                  m2_axi_arcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARPROT" *)
    output wire [2:0]                  m2_axi_arprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARQOS" *)
    output wire [3:0]                  m2_axi_arqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARREGION" *)
    output wire [3:0]                  m2_axi_arregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARVALID" *)
    output wire                        m2_axi_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi ARREADY" *)
    input  wire                        m2_axi_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi RID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m2_axi_rid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi RDATA" *)
    input  wire [AXI_DATA_WIDTH-1:0]   m2_axi_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi RRESP" *)
    input  wire [1:0]                  m2_axi_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi RLAST" *)
    input  wire                        m2_axi_rlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi RVALID" *)
    input  wire                        m2_axi_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m2_axi RREADY" *)
    output wire                        m2_axi_rready,

    // Master 3 -> HBM03_AXI (MC3)
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWID" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4, DATA_WIDTH 256, ADDR_WIDTH 64, ID_WIDTH 4, MAX_BURST_LENGTH 256, NUM_READ_OUTSTANDING 32, NUM_WRITE_OUTSTANDING 32" *)
    output wire [AXI_ID_WIDTH-1:0]     m3_axi_awid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m3_axi_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWLEN" *)
    output wire [7:0]                  m3_axi_awlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWSIZE" *)
    output wire [2:0]                  m3_axi_awsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWBURST" *)
    output wire [1:0]                  m3_axi_awburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWLOCK" *)
    output wire                        m3_axi_awlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWCACHE" *)
    output wire [3:0]                  m3_axi_awcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWPROT" *)
    output wire [2:0]                  m3_axi_awprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWQOS" *)
    output wire [3:0]                  m3_axi_awqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWREGION" *)
    output wire [3:0]                  m3_axi_awregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWVALID" *)
    output wire                        m3_axi_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi AWREADY" *)
    input  wire                        m3_axi_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi WDATA" *)
    output wire [AXI_DATA_WIDTH-1:0]   m3_axi_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi WSTRB" *)
    output wire [AXI_DATA_WIDTH/8-1:0] m3_axi_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi WLAST" *)
    output wire                        m3_axi_wlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi WVALID" *)
    output wire                        m3_axi_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi WREADY" *)
    input  wire                        m3_axi_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi BID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m3_axi_bid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi BRESP" *)
    input  wire [1:0]                  m3_axi_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi BVALID" *)
    input  wire                        m3_axi_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi BREADY" *)
    output wire                        m3_axi_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARID" *)
    output wire [AXI_ID_WIDTH-1:0]     m3_axi_arid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m3_axi_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARLEN" *)
    output wire [7:0]                  m3_axi_arlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARSIZE" *)
    output wire [2:0]                  m3_axi_arsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARBURST" *)
    output wire [1:0]                  m3_axi_arburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARLOCK" *)
    output wire                        m3_axi_arlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARCACHE" *)
    output wire [3:0]                  m3_axi_arcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARPROT" *)
    output wire [2:0]                  m3_axi_arprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARQOS" *)
    output wire [3:0]                  m3_axi_arqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARREGION" *)
    output wire [3:0]                  m3_axi_arregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARVALID" *)
    output wire                        m3_axi_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi ARREADY" *)
    input  wire                        m3_axi_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi RID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m3_axi_rid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi RDATA" *)
    input  wire [AXI_DATA_WIDTH-1:0]   m3_axi_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi RRESP" *)
    input  wire [1:0]                  m3_axi_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi RLAST" *)
    input  wire                        m3_axi_rlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi RVALID" *)
    input  wire                        m3_axi_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m3_axi RREADY" *)
    output wire                        m3_axi_rready,

    // Master 4 -> HBM04_AXI (MC4)
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWID" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4, DATA_WIDTH 256, ADDR_WIDTH 64, ID_WIDTH 4, MAX_BURST_LENGTH 256, NUM_READ_OUTSTANDING 32, NUM_WRITE_OUTSTANDING 32" *)
    output wire [AXI_ID_WIDTH-1:0]     m4_axi_awid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m4_axi_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWLEN" *)
    output wire [7:0]                  m4_axi_awlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWSIZE" *)
    output wire [2:0]                  m4_axi_awsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWBURST" *)
    output wire [1:0]                  m4_axi_awburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWLOCK" *)
    output wire                        m4_axi_awlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWCACHE" *)
    output wire [3:0]                  m4_axi_awcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWPROT" *)
    output wire [2:0]                  m4_axi_awprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWQOS" *)
    output wire [3:0]                  m4_axi_awqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWREGION" *)
    output wire [3:0]                  m4_axi_awregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWVALID" *)
    output wire                        m4_axi_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi AWREADY" *)
    input  wire                        m4_axi_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi WDATA" *)
    output wire [AXI_DATA_WIDTH-1:0]   m4_axi_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi WSTRB" *)
    output wire [AXI_DATA_WIDTH/8-1:0] m4_axi_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi WLAST" *)
    output wire                        m4_axi_wlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi WVALID" *)
    output wire                        m4_axi_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi WREADY" *)
    input  wire                        m4_axi_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi BID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m4_axi_bid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi BRESP" *)
    input  wire [1:0]                  m4_axi_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi BVALID" *)
    input  wire                        m4_axi_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi BREADY" *)
    output wire                        m4_axi_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARID" *)
    output wire [AXI_ID_WIDTH-1:0]     m4_axi_arid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m4_axi_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARLEN" *)
    output wire [7:0]                  m4_axi_arlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARSIZE" *)
    output wire [2:0]                  m4_axi_arsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARBURST" *)
    output wire [1:0]                  m4_axi_arburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARLOCK" *)
    output wire                        m4_axi_arlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARCACHE" *)
    output wire [3:0]                  m4_axi_arcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARPROT" *)
    output wire [2:0]                  m4_axi_arprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARQOS" *)
    output wire [3:0]                  m4_axi_arqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARREGION" *)
    output wire [3:0]                  m4_axi_arregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARVALID" *)
    output wire                        m4_axi_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi ARREADY" *)
    input  wire                        m4_axi_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi RID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m4_axi_rid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi RDATA" *)
    input  wire [AXI_DATA_WIDTH-1:0]   m4_axi_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi RRESP" *)
    input  wire [1:0]                  m4_axi_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi RLAST" *)
    input  wire                        m4_axi_rlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi RVALID" *)
    input  wire                        m4_axi_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m4_axi RREADY" *)
    output wire                        m4_axi_rready,

    // Master 5 -> HBM05_AXI (MC5)
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWID" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4, DATA_WIDTH 256, ADDR_WIDTH 64, ID_WIDTH 4, MAX_BURST_LENGTH 256, NUM_READ_OUTSTANDING 32, NUM_WRITE_OUTSTANDING 32" *)
    output wire [AXI_ID_WIDTH-1:0]     m5_axi_awid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m5_axi_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWLEN" *)
    output wire [7:0]                  m5_axi_awlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWSIZE" *)
    output wire [2:0]                  m5_axi_awsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWBURST" *)
    output wire [1:0]                  m5_axi_awburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWLOCK" *)
    output wire                        m5_axi_awlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWCACHE" *)
    output wire [3:0]                  m5_axi_awcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWPROT" *)
    output wire [2:0]                  m5_axi_awprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWQOS" *)
    output wire [3:0]                  m5_axi_awqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWREGION" *)
    output wire [3:0]                  m5_axi_awregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWVALID" *)
    output wire                        m5_axi_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi AWREADY" *)
    input  wire                        m5_axi_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi WDATA" *)
    output wire [AXI_DATA_WIDTH-1:0]   m5_axi_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi WSTRB" *)
    output wire [AXI_DATA_WIDTH/8-1:0] m5_axi_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi WLAST" *)
    output wire                        m5_axi_wlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi WVALID" *)
    output wire                        m5_axi_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi WREADY" *)
    input  wire                        m5_axi_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi BID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m5_axi_bid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi BRESP" *)
    input  wire [1:0]                  m5_axi_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi BVALID" *)
    input  wire                        m5_axi_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi BREADY" *)
    output wire                        m5_axi_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARID" *)
    output wire [AXI_ID_WIDTH-1:0]     m5_axi_arid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARADDR" *)
    output wire [AXI_ADDR_WIDTH-1:0]   m5_axi_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARLEN" *)
    output wire [7:0]                  m5_axi_arlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARSIZE" *)
    output wire [2:0]                  m5_axi_arsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARBURST" *)
    output wire [1:0]                  m5_axi_arburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARLOCK" *)
    output wire                        m5_axi_arlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARCACHE" *)
    output wire [3:0]                  m5_axi_arcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARPROT" *)
    output wire [2:0]                  m5_axi_arprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARQOS" *)
    output wire [3:0]                  m5_axi_arqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARREGION" *)
    output wire [3:0]                  m5_axi_arregion,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARVALID" *)
    output wire                        m5_axi_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi ARREADY" *)
    input  wire                        m5_axi_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi RID" *)
    input  wire [AXI_ID_WIDTH-1:0]     m5_axi_rid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi RDATA" *)
    input  wire [AXI_DATA_WIDTH-1:0]   m5_axi_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi RRESP" *)
    input  wire [1:0]                  m5_axi_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi RLAST" *)
    input  wire                        m5_axi_rlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi RVALID" *)
    input  wire                        m5_axi_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 m5_axi RREADY" *)
    output wire                        m5_axi_rready
);

    hbm_bench_top #(
        .NUM_PORTS      (6),
        .AXI_ADDR_WIDTH (AXI_ADDR_WIDTH),
        .AXI_DATA_WIDTH (AXI_DATA_WIDTH),
        .AXI_ID_WIDTH   (AXI_ID_WIDTH),
        .CSR_ADDR_WIDTH (CSR_ADDR_WIDTH)
    ) u_top (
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

        .m_axi_awid    ({m5_axi_awid,     m4_axi_awid,     m3_axi_awid,     m2_axi_awid,     m1_axi_awid,     m0_axi_awid}),
        .m_axi_awaddr  ({m5_axi_awaddr,   m4_axi_awaddr,   m3_axi_awaddr,   m2_axi_awaddr,   m1_axi_awaddr,   m0_axi_awaddr}),
        .m_axi_awlen   ({m5_axi_awlen,    m4_axi_awlen,    m3_axi_awlen,    m2_axi_awlen,    m1_axi_awlen,    m0_axi_awlen}),
        .m_axi_awsize  ({m5_axi_awsize,   m4_axi_awsize,   m3_axi_awsize,   m2_axi_awsize,   m1_axi_awsize,   m0_axi_awsize}),
        .m_axi_awburst ({m5_axi_awburst,  m4_axi_awburst,  m3_axi_awburst,  m2_axi_awburst,  m1_axi_awburst,  m0_axi_awburst}),
        .m_axi_awlock  ({m5_axi_awlock,   m4_axi_awlock,   m3_axi_awlock,   m2_axi_awlock,   m1_axi_awlock,   m0_axi_awlock}),
        .m_axi_awcache ({m5_axi_awcache,  m4_axi_awcache,  m3_axi_awcache,  m2_axi_awcache,  m1_axi_awcache,  m0_axi_awcache}),
        .m_axi_awprot  ({m5_axi_awprot,   m4_axi_awprot,   m3_axi_awprot,   m2_axi_awprot,   m1_axi_awprot,   m0_axi_awprot}),
        .m_axi_awqos   ({m5_axi_awqos,    m4_axi_awqos,    m3_axi_awqos,    m2_axi_awqos,    m1_axi_awqos,    m0_axi_awqos}),
        .m_axi_awregion({m5_axi_awregion, m4_axi_awregion, m3_axi_awregion, m2_axi_awregion, m1_axi_awregion, m0_axi_awregion}),
        .m_axi_awvalid ({m5_axi_awvalid,  m4_axi_awvalid,  m3_axi_awvalid,  m2_axi_awvalid,  m1_axi_awvalid,  m0_axi_awvalid}),
        .m_axi_awready ({m5_axi_awready,  m4_axi_awready,  m3_axi_awready,  m2_axi_awready,  m1_axi_awready,  m0_axi_awready}),

        .m_axi_wdata   ({m5_axi_wdata,    m4_axi_wdata,    m3_axi_wdata,    m2_axi_wdata,    m1_axi_wdata,    m0_axi_wdata}),
        .m_axi_wstrb   ({m5_axi_wstrb,    m4_axi_wstrb,    m3_axi_wstrb,    m2_axi_wstrb,    m1_axi_wstrb,    m0_axi_wstrb}),
        .m_axi_wlast   ({m5_axi_wlast,    m4_axi_wlast,    m3_axi_wlast,    m2_axi_wlast,    m1_axi_wlast,    m0_axi_wlast}),
        .m_axi_wvalid  ({m5_axi_wvalid,   m4_axi_wvalid,   m3_axi_wvalid,   m2_axi_wvalid,   m1_axi_wvalid,   m0_axi_wvalid}),
        .m_axi_wready  ({m5_axi_wready,   m4_axi_wready,   m3_axi_wready,   m2_axi_wready,   m1_axi_wready,   m0_axi_wready}),

        .m_axi_bid     ({m5_axi_bid,      m4_axi_bid,      m3_axi_bid,      m2_axi_bid,      m1_axi_bid,      m0_axi_bid}),
        .m_axi_bresp   ({m5_axi_bresp,    m4_axi_bresp,    m3_axi_bresp,    m2_axi_bresp,    m1_axi_bresp,    m0_axi_bresp}),
        .m_axi_bvalid  ({m5_axi_bvalid,   m4_axi_bvalid,   m3_axi_bvalid,   m2_axi_bvalid,   m1_axi_bvalid,   m0_axi_bvalid}),
        .m_axi_bready  ({m5_axi_bready,   m4_axi_bready,   m3_axi_bready,   m2_axi_bready,   m1_axi_bready,   m0_axi_bready}),

        .m_axi_arid    ({m5_axi_arid,     m4_axi_arid,     m3_axi_arid,     m2_axi_arid,     m1_axi_arid,     m0_axi_arid}),
        .m_axi_araddr  ({m5_axi_araddr,   m4_axi_araddr,   m3_axi_araddr,   m2_axi_araddr,   m1_axi_araddr,   m0_axi_araddr}),
        .m_axi_arlen   ({m5_axi_arlen,    m4_axi_arlen,    m3_axi_arlen,    m2_axi_arlen,    m1_axi_arlen,    m0_axi_arlen}),
        .m_axi_arsize  ({m5_axi_arsize,   m4_axi_arsize,   m3_axi_arsize,   m2_axi_arsize,   m1_axi_arsize,   m0_axi_arsize}),
        .m_axi_arburst ({m5_axi_arburst,  m4_axi_arburst,  m3_axi_arburst,  m2_axi_arburst,  m1_axi_arburst,  m0_axi_arburst}),
        .m_axi_arlock  ({m5_axi_arlock,   m4_axi_arlock,   m3_axi_arlock,   m2_axi_arlock,   m1_axi_arlock,   m0_axi_arlock}),
        .m_axi_arcache ({m5_axi_arcache,  m4_axi_arcache,  m3_axi_arcache,  m2_axi_arcache,  m1_axi_arcache,  m0_axi_arcache}),
        .m_axi_arprot  ({m5_axi_arprot,   m4_axi_arprot,   m3_axi_arprot,   m2_axi_arprot,   m1_axi_arprot,   m0_axi_arprot}),
        .m_axi_arqos   ({m5_axi_arqos,    m4_axi_arqos,    m3_axi_arqos,    m2_axi_arqos,    m1_axi_arqos,    m0_axi_arqos}),
        .m_axi_arregion({m5_axi_arregion, m4_axi_arregion, m3_axi_arregion, m2_axi_arregion, m1_axi_arregion, m0_axi_arregion}),
        .m_axi_arvalid ({m5_axi_arvalid,  m4_axi_arvalid,  m3_axi_arvalid,  m2_axi_arvalid,  m1_axi_arvalid,  m0_axi_arvalid}),
        .m_axi_arready ({m5_axi_arready,  m4_axi_arready,  m3_axi_arready,  m2_axi_arready,  m1_axi_arready,  m0_axi_arready}),

        .m_axi_rid     ({m5_axi_rid,      m4_axi_rid,      m3_axi_rid,      m2_axi_rid,      m1_axi_rid,      m0_axi_rid}),
        .m_axi_rdata   ({m5_axi_rdata,    m4_axi_rdata,    m3_axi_rdata,    m2_axi_rdata,    m1_axi_rdata,    m0_axi_rdata}),
        .m_axi_rresp   ({m5_axi_rresp,    m4_axi_rresp,    m3_axi_rresp,    m2_axi_rresp,    m1_axi_rresp,    m0_axi_rresp}),
        .m_axi_rlast   ({m5_axi_rlast,    m4_axi_rlast,    m3_axi_rlast,    m2_axi_rlast,    m1_axi_rlast,    m0_axi_rlast}),
        .m_axi_rvalid  ({m5_axi_rvalid,   m4_axi_rvalid,   m3_axi_rvalid,   m2_axi_rvalid,   m1_axi_rvalid,   m0_axi_rvalid}),
        .m_axi_rready  ({m5_axi_rready,   m4_axi_rready,   m3_axi_rready,   m2_axi_rready,   m1_axi_rready,   m0_axi_rready})
    );

endmodule
