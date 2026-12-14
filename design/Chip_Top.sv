`timescale 1ns/1ps
//=============================================================================
// Chip_Top.sv
//
// Hardware top-level for net_stack on the Nexys A7-100T: a PLL (100 MHz
// board clock -> 50 MHz RMII clock), a PHY reset sequencer, the 50 MHz
// reference clock forwarded to the PHY via an ODDR -- and, for now, a
// direct loopback from net_stack's data_out straight back into its own
// data_in. That loopback is a stand-in for a real application: it exercises
// app_udp_tx and the TX arbiter on real hardware before any actual
// processing logic exists. ARP and ICMP need no loopback -- those reply on
// their own, independent of data_in/data_out.
//
// Loopback addressing: dst_mac_in/dst_ip_in/dst_port_in are wired straight
// from peer_mac/peer_ip/peer_port (whatever net_stack just latched as the
// sender) -- the same "save src as dst" pattern a real application will
// need to follow, just with zero processing in between and nothing of its
// own to save (net_stack's own latch inside app_udp_tx does the holding).
//
// No 7-segment / LED debug yet -- add taps (frame_dropped, mac_reject,
// app_busy, icmp_busy) once there's a reason to look at them on hardware.
//
// Requires a Clocking Wizard IP named clk_wiz_0, generated in Vivado's IP
// Catalog: input clk_in1 = 100 MHz, output clk_out1 = 50 MHz, active-low
// reset input "resetn", "locked" output -- this is a black-box reference
// until that IP is generated; synthesis/elaboration will not resolve it
// otherwise.
//=============================================================================
module Chip_Top #(
    parameter int          PHY_RST_W = 20,   // ~21 ms PHY reset hold at 50 MHz; sim overrides lower
    parameter logic [47:0] MAC_ADDR  = 48'h02_00_00_00_00_01,
    parameter logic [31:0] OUR_IP    = {8'd192, 8'd168, 8'd1, 8'd2},
    parameter logic [15:0] LISTEN_PORT = 16'd5000,
    parameter int          MAX_CHUNK = 1024
)(
    input  logic       clk,          // 100 MHz board oscillator
    input  logic       rst_n,        // active-low reset button

    // Ethernet RMII / PHY          // Connected to PHY L8081 RMII
    input  logic [1:0] rmii_rxd,
    input  logic       rmii_crs_dv,
    output logic [1:0] rmii_txd,
    output logic       rmii_tx_en,
    output logic       eth_refclk,   // 50 MHz to PHY (via ODDR)
    output logic       eth_rstn      // PHY reset, active low
);

    logic clk50, locked, sys_rst_n;

    //-------------------------------------------------------------------------
    // Clocking & reset
    //-------------------------------------------------------------------------
    clk_wiz_0 clock_gen_50 (
        .clk_in1 (clk),
        .resetn  (rst_n),            // raw reset into the PLL
        .locked  (locked),
        .clk_out1(clk50)
    );

    assign sys_rst_n = locked & rst_n;   // downstream reset, lock-qualified

    // 50 MHz out to the PHY, launched from the IOB register
    ODDR #(.DDR_CLK_EDGE("SAME_EDGE"), .INIT(1'b0), .SRTYPE("SYNC"))
    u_refclk_fwd (
        .Q  (eth_refclk),
        .C  (clk50),
        .CE (1'b1),
        .D1 (1'b1),
        .D2 (1'b0),
        .R  (1'b0),
        .S  (1'b0)
    );

    // PHY reset sequencer: hold low ~21 ms after PLL lock, then release
    logic [PHY_RST_W-1:0] phy_rst_cnt;
    always_ff @(posedge clk50 or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            phy_rst_cnt <= '0;
            eth_rstn    <= 1'b0;
        end else if (!(&phy_rst_cnt))
            phy_rst_cnt <= phy_rst_cnt + 1'b1;
        else
            eth_rstn    <= 1'b1;
    end

    //-------------------------------------------------------------------------
    // net_stack
    //-------------------------------------------------------------------------
    logic [7:0]  data_out, data_in;
    logic        valid_out, last_out, ready_out;
    logic        valid_in,  last_in,  ready_in;
    logic [47:0] peer_mac,  dst_mac_in;
    logic [31:0] peer_ip,   dst_ip_in;
    logic [15:0] peer_port, dst_port_in;
    logic        frame_dropped, mac_reject, app_busy, icmp_busy;

    net_stack #(
        .MAC_ADDR   (MAC_ADDR),
        .OUR_IP     (OUR_IP),
        .LISTEN_PORT(LISTEN_PORT),
        .MAX_CHUNK  (MAX_CHUNK)
    ) u_net_stack (
        .clk50         (clk50),
        .rst_n         (sys_rst_n),

        .rmii_rxd      (rmii_rxd),
        .rmii_crs_dv   (rmii_crs_dv),
        .rmii_txd      (rmii_txd),
        .rmii_tx_en    (rmii_tx_en),

        // data_in/data_out looped straight back together below
        .data_in       (data_in),
        .valid_in      (valid_in),
        .last_in       (last_in),
        .ready_in      (ready_in),
        .dst_mac_in    (dst_mac_in),
        .dst_ip_in     (dst_ip_in),
        .dst_port_in   (dst_port_in),

        .data_out      (data_out),
        .valid_out     (valid_out),
        .last_out      (last_out),
        .ready_out     (ready_out),
        .peer_mac      (peer_mac),
        .peer_ip       (peer_ip),
        .peer_port     (peer_port),

        .frame_dropped (frame_dropped),
        .mac_reject    (mac_reject),
        .app_busy      (app_busy),
        .icmp_busy     (icmp_busy)
    );

    //-------------------------------------------------------------------------
    // Loopback stub: data_out -> data_in, addressed back to whoever sent it.
    // Replace this block with a real application later; everything above it
    // (clocking, reset, net_stack) stays the same.
    //-------------------------------------------------------------------------
    assign data_in    = data_out;
    assign valid_in    = valid_out;
    assign last_in     = last_out;
    assign ready_out    = ready_in;     // backpressure flows straight through
    assign dst_mac_in  = peer_mac;
    assign dst_ip_in   = peer_ip;
    assign dst_port_in = peer_port;

endmodule
