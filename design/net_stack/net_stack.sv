`timescale 1ns/1ps
//=============================================================================
// net_stack.sv
//
// The network stack, one module:
//
//                       +-> udp_rx ---------+-> data_out/peer_* (to app)
//   RMII -> rx_ethernet-+                   |
//                       +-> arp_responder --+----------> port A \
//                       +-> icmp_responder -+----------> port C  +-> tx_mux3 -> tx_ethernet -> RMII
//                       |                                       /
//                       +-------------------- app_udp_tx <- data_in (from app) -> port B
//
// All three RX parsers tap the same FIFO read stream (rd_ready is udp_rx's;
// arp_responder and icmp_responder observe the handshake passively). Each
// is selective by construction, so no explicit dispatcher logic is needed
// -- the "dispatch" is every parser bailing on frames that aren't its own.
//
// Application interface (the former "Add Stream Inputs/Outputs" placeholders):
//   * data_out/valid_out/last_out/ready_out -- decoded UDP payload addressed
//     to LISTEN_PORT, flowing OUT to the app as a real valid/ready stream
//     (the app can backpressure via ready_out; udp_rx stalls the whole
//     shared RX tap to match). peer_mac/peer_ip/peer_port identify who sent
//     it -- these are LIVE and get overwritten by the next inbound request,
//     so the app must capture its own copy if it needs it later.
//   * data_in/valid_in/last_in/ready_in -- raw bytes flowing IN from the
//     app, destined for dst_mac_in/dst_ip_in/dst_port_in (sampled on the
//     first byte of each message -- typically the peer_mac/ip/port the app
//     captured when it received the request it's replying to). app_udp_tx
//     wraps the bytes into UDP datagram(s) to that destination, chunking
//     automatically if the app's message is bigger than one datagram.
//
// In Chip_Top: replace the udp_echo_system instance with net_stack
// (identical ports). Behavior added: the FPGA now answers ARP -- after
// programming, `arp -a` on the PC shows MAC_ADDR against OUR_IP, ping's
// address resolution succeeds -- and now answers the ping itself too
// (ICMP echo request/reply) -- and unicast UDP needs no netsh tricks.
//=============================================================================
module net_stack #(
    parameter logic [47:0] MAC_ADDR    = 48'h02_00_00_00_00_01,
    parameter logic [31:0] OUR_IP      = {8'd192, 8'd168, 8'd1, 8'd2},
    parameter logic [15:0] LISTEN_PORT = 16'd5000,
    parameter int          FIFO_DEPTH  = 2048,
    parameter int          MAX_CHUNK   = 1024
)(
    input  logic       clk50,
    input  logic       rst_n,

    // RMII pins
    input  logic [1:0] rmii_rxd,
    input  logic       rmii_crs_dv,
    output logic [1:0] rmii_txd,
    output logic       rmii_tx_en,

    // Application stream IN: raw bytes -> net_stack builds the UDP reply.
    // dst_*_in is the reply's destination, supplied by the app (sampled on
    // the first byte of each message) -- typically whatever it captured
    // from peer_mac/peer_ip/peer_port when it received the request.
    input  logic [7:0]  data_in,
    input  logic        valid_in,
    input  logic        last_in,
    output logic        ready_in,
    input  logic [47:0] dst_mac_in,
    input  logic [31:0] dst_ip_in,
    input  logic [15:0] dst_port_in,

    // Application stream OUT: decoded UDP payload addressed to LISTEN_PORT
    output logic [7:0]  data_out,
    output logic        valid_out,
    output logic        last_out,
    input  logic        ready_out,
    output logic [47:0] peer_mac,
    output logic [31:0] peer_ip,
    output logic [15:0] peer_port,

    // Taps for display / debug
    output logic       frame_dropped,
    output logic       mac_reject,
    output logic       app_busy,
    output logic       icmp_busy
);

    // RX stream (shared by all three parsers)
    logic [7:0]  rd_data;
    logic        rd_last, rd_valid, rd_ready;

    // producers -> arbiter
    logic [47:0] a_dst_mac,  b_dst_mac,  c_dst_mac;
    logic [15:0] a_type,     b_type,     c_type;
    logic [7:0]  a_data,     b_data,     c_data;
    logic        a_valid, a_last, a_ready;
    logic        b_valid, b_last, b_ready;
    logic        c_valid, c_last, c_ready;

    // arbiter -> tx
    logic [47:0] dst_mac;
    logic [15:0] ether_type;
    logic [7:0]  pl_data;
    logic        pl_valid, pl_last, pl_ready;

    rx_ethernet #(.MAC_ADDR(MAC_ADDR), .FIFO_DEPTH(FIFO_DEPTH)) u_rx (
        .clk50         (clk50),
        .rst_n         (rst_n),
        .rmii_rxd      (rmii_rxd),
        .rmii_crs_dv   (rmii_crs_dv),
        .rd_data       (rd_data),
        .rd_last       (rd_last),
        .rd_valid      (rd_valid),
        .rd_ready      (rd_ready),
        .frame_dropped (frame_dropped),
        .mac_reject    (mac_reject)
    );

    udp_rx #(.LISTEN_PORT(LISTEN_PORT)) u_udp (
        .clk       (clk50),
        .rst_n     (rst_n),
        .rd_data   (rd_data),
        .rd_valid  (rd_valid),
        .rd_last   (rd_last),
        .rd_ready  (rd_ready),
        .pay_data  (data_out),
        .pay_valid (valid_out),
        .pay_last  (last_out),
        .pay_ready (ready_out),
        .src_mac   (peer_mac),
        .src_ip    (peer_ip),
        .src_port  (peer_port)
    );

    arp_responder #(.OUR_MAC(MAC_ADDR), .OUR_IP(OUR_IP)) u_arp (
        .clk        (clk50),
        .rst_n      (rst_n),
        .rd_data    (rd_data),
        .rd_valid   (rd_valid),
        .rd_last    (rd_last),
        .rd_ready   (rd_ready),
        .dst_mac    (a_dst_mac),
        .ether_type (a_type),
        .pl_data    (a_data),
        .pl_valid   (a_valid),
        .pl_last    (a_last),
        .pl_ready   (a_ready)
    );

    app_udp_tx #(.OUR_IP(OUR_IP), .LISTEN_PORT(LISTEN_PORT), .MAX_CHUNK(MAX_CHUNK)) u_app_tx (
        .clk         (clk50),
        .rst_n       (rst_n),
        .app_data    (data_in),
        .app_valid   (valid_in),
        .app_last    (last_in),
        .app_ready   (ready_in),
        .dst_mac_in  (dst_mac_in),
        .dst_ip_in   (dst_ip_in),
        .dst_port_in (dst_port_in),
        .dst_mac     (b_dst_mac),
        .ether_type  (b_type),
        .pl_data     (b_data),
        .pl_valid    (b_valid),
        .pl_last     (b_last),
        .pl_ready    (b_ready),
        .busy        (app_busy)
    );

    icmp_responder #(.OUR_MAC(MAC_ADDR), .OUR_IP(OUR_IP)) u_icmp (
        .clk        (clk50),
        .rst_n      (rst_n),
        .rd_data    (rd_data),
        .rd_valid   (rd_valid),
        .rd_last    (rd_last),
        .rd_ready   (rd_ready),
        .dst_mac    (c_dst_mac),
        .ether_type (c_type),
        .pl_data    (c_data),
        .pl_valid   (c_valid),
        .pl_last    (c_last),
        .pl_ready   (c_ready),
        .busy       (icmp_busy)
    );

    tx_mux3 u_mux (
        .clk         (clk50),
        .rst_n       (rst_n),
        // PRIORITY: ARP wins over everything else -- replies should be
        // prompt and are tiny
        .a_dst_mac   (a_dst_mac),
        .a_ether_type(a_type),
        .a_pl_data   (a_data),
        .a_pl_valid  (a_valid),
        .a_pl_last   (a_last),
        .a_pl_ready  (a_ready),
        // Application UDP replies are next in priority
        .b_dst_mac   (b_dst_mac),
        .b_ether_type(b_type),
        .b_pl_data   (b_data),
        .b_pl_valid  (b_valid),
        .b_pl_last   (b_last),
        .b_pl_ready  (b_ready),
        // ICMP (ping) is last in priority
        .c_dst_mac   (c_dst_mac),
        .c_ether_type(c_type),
        .c_pl_data   (c_data),
        .c_pl_valid  (c_valid),
        .c_pl_last   (c_last),
        .c_pl_ready  (c_ready),

        .dst_mac     (dst_mac),
        .ether_type  (ether_type),
        .pl_data     (pl_data),
        .pl_valid    (pl_valid),
        .pl_last     (pl_last),
        .pl_ready    (pl_ready)
    );

    tx_ethernet #(.SRC_MAC(MAC_ADDR)) u_tx (
        .clk50      (clk50),
        .rst_n      (rst_n),
        .dst_mac    (dst_mac),
        .ether_type (ether_type),
        .pl_data    (pl_data),
        .pl_valid   (pl_valid),
        .pl_last    (pl_last),
        .pl_ready   (pl_ready),
        .rmii_txd   (rmii_txd),
        .rmii_tx_en (rmii_tx_en),
        .busy       ()
    );

endmodule
