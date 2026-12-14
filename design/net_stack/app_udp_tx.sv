`timescale 1ns/1ps
//=============================================================================
// app_udp_tx.sv
//
// Takes a raw byte stream from an application (image processing, etc.) and
// turns it into UDP datagram(s) addressed to whatever destination the
// application supplies alongside the data. The application still builds no
// MAC/IP/UDP header and does no chunking -- it just supplies the 3-tuple
// (dst_mac_in/dst_ip_in/dst_port_in) once per message, same way it supplies
// data: this module does the rest.
//
// Addressing is explicit, not inferred: earlier revisions read udp_rx's
// live peer_mac/peer_ip/peer_port directly, which breaks the moment there's
// real processing latency between receiving a request and sending the
// reply -- a second request from a different peer could overwrite those
// live signals before the first reply even starts. The application is
// therefore responsible for capturing the request's source MAC/IP/port the
// moment it receives it (e.g. net_stack's peer_mac/peer_ip/peer_port,
// sampled off data_out) and holding its own copy until it's ready to reply.
//
// Chunking: a single UDP datagram tops out around 1472 bytes before IP
// fragmentation would be needed (not supported here, same as the rest of
// this design), so a message longer than MAX_CHUNK bytes (app_last not yet
// seen) is automatically split into multiple back-to-back datagrams, all to
// the same destination. The split is purely length-based -- no sequence
// number or reassembly header is added here. If the receiving application
// needs to put chunks back in order, that's its own protocol layered on
// top, same way TCP's segment boundaries are invisible to the IP layer
// underneath.
//
// Destination is latched once, on the FIRST byte of a new message (right
// after the previous message's final chunk is accepted) -- not re-latched
// per chunk, so a multi-chunk reply stays addressed to one destination even
// if dst_mac_in/dst_ip_in/dst_port_in change while this reply is in flight
// (the application is free to move on to preparing the next message's
// address as soon as this one's first byte has been accepted).
//
// Backpressure: unlike udp_echo's "busy -> drop" policy (fine for
// unsolicited pings the sender will retry), the application is a
// cooperative, in-chip producer that can simply wait -- so app_ready drops
// to 0 while a chunk is sending instead of silently discarding data.
//
// v1 limitation: no zero-length message support (app_valid must go high at
// least once per message); counters are fixed at 11 bits like the rest of
// this design's producers, so MAX_CHUNK must be <= 2047 (and <= 1472 to
// avoid needing IP fragmentation, which isn't supported anywhere here).
//=============================================================================
module app_udp_tx #(
    parameter logic [31:0] OUR_IP      = {8'd192, 8'd168, 8'd1, 8'd2},
    parameter logic [15:0] LISTEN_PORT = 16'd5000,
    parameter int          MAX_CHUNK   = 1024          // bytes per UDP datagram
)(
    input  logic        clk,
    input  logic        rst_n,

    // Raw application stream in
    input  logic [7:0]  app_data,
    input  logic        app_valid,
    input  logic        app_last,
    output logic        app_ready,

    // Destination for this message, supplied by the application -- sampled
    // on the first accepted byte, held for the whole message.
    input  logic [47:0] dst_mac_in,
    input  logic [31:0] dst_ip_in,
    input  logic [15:0] dst_port_in,

    // TX request (to the arbiter)
    output logic [47:0] dst_mac,
    output logic [15:0] ether_type,
    output logic [7:0]  pl_data,
    output logic        pl_valid,
    output logic        pl_last,
    input  logic        pl_ready,

    output logic        busy
);

    assign ether_type = 16'h0800;

    typedef enum logic [1:0] {CAPTURE, SEND} state_t;
    state_t state;

    wire capturing = (state == CAPTURE);

    //-------------------------------------------------------------------------
    // Chunk buffer
    //-------------------------------------------------------------------------
    (* ram_style = "block" *) logic [7:0] ram [MAX_CHUNK];

    logic [10:0] wcnt;         // CAPTURE: fill count. SEND: frozen chunk length.
    logic [10:0] raddr;
    logic [7:0]  ram_q;

    logic        mid_message;  // 1 once dst_*_q has been latched for this message
    logic        final_chunk;  // this chunk ends the whole application message
    logic [47:0] dst_mac_q;
    logic [31:0] dst_ip_q;
    logic [15:0] dst_port_q;

    wire app_fire = app_valid && app_ready;
    assign app_ready = capturing && (wcnt < 11'(MAX_CHUNK));

    always_ff @(posedge clk) begin                       // write port
        if (capturing && app_fire)
            ram[wcnt] <= app_data;
    end

    wire advance = pl_valid && pl_ready;
    wire rd_en   = capturing || advance;

    always_ff @(posedge clk) begin                       // read port
        if (rd_en)
            ram_q <= ram[raddr];
    end

    //-------------------------------------------------------------------------
    // Reply builder: fresh 20-byte IP header + 8-byte UDP header + chunk.
    //-------------------------------------------------------------------------
    logic [10:0] idx_tx;

    localparam logic [10:0] HDR_LEN = 11'd28;             // 20 IP + 8 UDP

    wire [15:0] udp_total   = 16'd8  + {5'b0, wcnt};
    wire [15:0] ip_total    = 16'd20 + udp_total;
    wire [10:0] total_reply = HDR_LEN + wcnt;
    wire        in_tx_data  = (idx_tx >= HDR_LEN);

    function automatic logic [15:0] fold(input logic [31:0] s);
        logic [31:0] t;
        t = (s & 32'h0000FFFF) + (s >> 16);
        t = (t & 32'h0000FFFF) + (t >> 16);
        return ~t[15:0];
    endfunction

    wire [31:0] csum_acc = 32'h4500 + ip_total + 32'h0001 + 32'h0000
                         + 32'h4011                         // TTL=64, protocol=UDP
                         + OUR_IP[31:16]   + OUR_IP[15:0]
                         + dst_ip_q[31:16] + dst_ip_q[15:0];
    wire [15:0] ip_csum = fold(csum_acc);

    function automatic logic [7:0] hdr_byte(input logic [10:0] i);
        case (i)
            11'd0:  return 8'h45;
            11'd1:  return 8'h00;
            11'd2:  return ip_total[15:8];
            11'd3:  return ip_total[7:0];
            11'd4:  return 8'h00;                           // identification
            11'd5:  return 8'h01;
            11'd6:  return 8'h00;                           // flags/fragment
            11'd7:  return 8'h00;
            11'd8:  return 8'h40;                           // TTL = 64
            11'd9:  return 8'h11;                           // protocol = UDP
            11'd10: return ip_csum[15:8];
            11'd11: return ip_csum[7:0];
            11'd12: return OUR_IP[31:24];
            11'd13: return OUR_IP[23:16];
            11'd14: return OUR_IP[15:8];
            11'd15: return OUR_IP[7:0];
            11'd16: return dst_ip_q[31:24];
            11'd17: return dst_ip_q[23:16];
            11'd18: return dst_ip_q[15:8];
            11'd19: return dst_ip_q[7:0];
            11'd20: return LISTEN_PORT[15:8];               // reply src port
            11'd21: return LISTEN_PORT[7:0];
            11'd22: return dst_port_q[15:8];                 // reply dst port
            11'd23: return dst_port_q[7:0];
            11'd24: return udp_total[15:8];
            11'd25: return udp_total[7:0];
            default: return 8'h00;                           // 26,27: UDP csum = 0
        endcase
    endfunction

    assign pl_valid = (state == SEND);
    assign pl_data  = in_tx_data ? ram_q : hdr_byte(idx_tx);
    assign pl_last  = (state == SEND) && (idx_tx == total_reply - 11'd1);
    assign dst_mac  = dst_mac_q;
    assign busy     = (state == SEND);

    //-------------------------------------------------------------------------
    // Control
    //-------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= CAPTURE;
            wcnt        <= '0;
            raddr       <= '0;
            idx_tx      <= '0;
            mid_message <= 1'b0;
            final_chunk <= 1'b0;
            dst_mac_q   <= '0;
            dst_ip_q    <= '0;
            dst_port_q  <= '0;
        end else begin
            case (state)
                CAPTURE: if (app_fire) begin
                    if (!mid_message) begin                 // first byte of a new message
                        dst_mac_q   <= dst_mac_in;
                        dst_ip_q    <= dst_ip_in;
                        dst_port_q  <= dst_port_in;
                        mid_message <= 1'b1;
                    end
                    wcnt <= wcnt + 11'd1;
                    if (app_last || wcnt == 11'(MAX_CHUNK) - 11'd1) begin
                        final_chunk <= app_last;
                        idx_tx      <= '0;
                        raddr       <= '0;
                        state       <= SEND;
                    end
                end

                SEND: if (advance) begin
                    idx_tx <= idx_tx + 11'd1;
                    if (idx_tx >= HDR_LEN - 11'd1)
                        raddr <= raddr + 11'd1;
                    if (pl_last) begin
                        wcnt  <= '0;
                        state <= CAPTURE;
                        if (final_chunk) mid_message <= 1'b0;
                    end
                end

                default: state <= CAPTURE;
            endcase
        end
    end

endmodule
