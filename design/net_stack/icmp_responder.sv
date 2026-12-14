`timescale 1ns/1ps
//=============================================================================
// icmp_responder.sv
//
// Answers ICMP echo requests (ping) addressed to OUR_IP. Sits alongside
// arp_responder and udp_echo, tapping the same shared FIFO read stream
// (rd_ready is owned by udp_rx and is constant 1; this module only
// observes the handshake, same pattern as arp_responder).
//
// Frame layout assumed (no VLAN tag, no IP options -- IHL must be 5):
//
//   0-5    DA
//   6-11   SA                 -> latched as the reply's destination MAC
//   12-13  EtherType          must be 08 00 (IPv4)
//   14     Version/IHL        must be 45
//   16-17  Total Length       -> latched; the real end of the ICMP message.
//                                 Frames are zero-padded to the 60-byte
//                                 Ethernet minimum, so a short ping (under
//                                 ~18 bytes of data) arrives with trailing
//                                 pad bytes after it -- rd_last (end of
//                                 frame) is NOT the end of real data, same
//                                 reason udp_rx tracks its own UDP length
//                                 field instead of trusting rd_last.
//   23     Protocol           must be 01 (ICMP)
//   26-29  Source IP          -> latched as the reply's destination IP
//   30-33  Destination IP     must equal OUR_IP
//   34     ICMP Type          must be 08 (echo request)
//   35     ICMP Code          passed through, not checked
//   36-37  ICMP Checksum      -> latched, patched for the reply
//   38..   Identifier/Sequence/Data -> buffered verbatim, replayed in the reply
//
// The ICMP checksum covers variable-length data, so instead of re-summing
// it from scratch (which would mean walking the whole message twice), the
// reply reuses the request's checksum and patches it for the only field
// that changes -- Type 8 -> 0 -- via the standard incremental-update
// identity (RFC 1624, eq. 3):
//
//     HC' = ~(~HC + ~m + m')          (16-bit ones'-complement add)
//
// where m/m' are the old/new value of the 16-bit word at the changed
// position (Type+Code here). Code is untouched by an echo reply, so m and
// m' differ only in the upper (Type) byte -- id, sequence and data stream
// back unmodified, which is exactly why patching beats recomputing.
//
// Busy policy (v1): same as udp_echo -- a ping arriving while a reply is
// still transmitting is dropped; the buffer must not be overwritten mid-send.
//=============================================================================
module icmp_responder #(
    parameter logic [47:0] OUR_MAC = 48'h02_00_00_00_00_01,
    parameter logic [31:0] OUR_IP  = {8'd192, 8'd168, 8'd1, 8'd2}
)(
    input  logic        clk,
    input  logic        rst_n,

    // Tap on the FIFO read stream
    input  logic [7:0]  rd_data,
    input  logic        rd_valid,
    input  logic        rd_last,
    input  logic        rd_ready,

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

    wire take = rd_valid && rd_ready;

    typedef enum logic [1:0] {CAPTURE, SEND} state_t;
    state_t state;

    //-------------------------------------------------------------------------
    // Parse-side state: frame byte counter, sticky match bit (same approach
    // as arp_responder), latched peer identity and original checksum.
    //-------------------------------------------------------------------------
    logic [10:0] cnt;
    logic        hit;
    logic [47:0] sha;          // SA -> reply dst MAC
    logic [31:0] spa;          // source IP -> reply dst IP
    logic [15:0] ip_tot;       // IP Total Length -> real end of ICMP data
    logic [15:0] orig_csum;    // request's ICMP checksum, patched for the reply

    wire capturing = (state == CAPTURE);
    wire in_tail   = take && (cnt >= 11'd38);   // id+sequence+data, buffered verbatim

    //-------------------------------------------------------------------------
    // Tail buffer (id + sequence + data). Same "ram_q one cycle ahead of the
    // read index" pipeline as udp_echo, raddr starting to advance one cycle
    // before the tail is reached.
    //-------------------------------------------------------------------------
    (* ram_style = "block" *) logic [7:0] ram [2048];

    logic [10:0] wcnt;                 // capture write pointer (tail bytes only)
    logic [10:0] tlen;                 // captured tail length
    logic [10:0] raddr;
    logic [7:0]  ram_q;

    wire advance = pl_valid && pl_ready;
    wire rd_en   = capturing || advance;

    always_ff @(posedge clk) begin                       // write port
        if (capturing && in_tail)
            ram[wcnt] <= rd_data;
    end

    always_ff @(posedge clk) begin                       // read port
        if (rd_en)
            ram_q <= ram[raddr];
    end

    //-------------------------------------------------------------------------
    // Required-field check
    //-------------------------------------------------------------------------
    function automatic logic [7:0] want(input logic [10:0] idx);
        case (idx)
            11'd12: return 8'h08;  11'd13: return 8'h00;   // EtherType = IPv4
            11'd14: return 8'h45;                          // version/IHL
            11'd23: return 8'h01;                          // protocol = ICMP
            11'd34: return 8'h08;                          // ICMP type = echo request
            default: return 8'h00;
        endcase
    endfunction

    wire checked_offset = (cnt == 11'd12) || (cnt == 11'd13) || (cnt == 11'd14) ||
                           (cnt == 11'd23) || (cnt == 11'd34);

    //-------------------------------------------------------------------------
    // Reply builder: fresh 20-byte IP header + patched 4-byte ICMP
    // type/code/checksum + the buffered tail.
    //-------------------------------------------------------------------------
    logic        sending, pending;
    logic [47:0] sha_q;
    logic [31:0] spa_q;
    logic [15:0] new_csum;
    logic [10:0] idx_tx;                                   // reply byte index

    wire [15:0] icmp_len    = 16'd4 + {5'b0, tlen};         // type/code/csum + tail
    wire [15:0] ip_total    = 16'd20 + icmp_len;
    wire [10:0] total_reply = 11'd24 + tlen;                // 20 IP + 4 ICMP hdr + tail
    wire        in_tx_tail  = (idx_tx >= 11'd24);

    function automatic logic [15:0] fold(input logic [31:0] s);
        logic [31:0] t;
        t = (s & 32'h0000FFFF) + (s >> 16);
        t = (t & 32'h0000FFFF) + (t >> 16);
        return ~t[15:0];
    endfunction

    wire [31:0] csum_acc = 32'h4500 + ip_total + 32'h0001 + 32'h0000
                         + 32'h4001                          // TTL=64, protocol=ICMP
                         + OUR_IP[31:16] + OUR_IP[15:0]
                         + spa_q[31:16]  + spa_q[15:0];
    wire [15:0] ip_csum = fold(csum_acc);

    // RFC 1624 incremental checksum update (16-bit ones'-complement add with
    // end-around carry): only the Type byte changes, 8 -> 0.
    function automatic logic [15:0] add16(input logic [15:0] a, input logic [15:0] b);
        logic [16:0] s;
        s = {1'b0, a} + {1'b0, b};
        return s[16] ? (s[15:0] + 16'd1) : s[15:0];
    endfunction

    wire [15:0] patched_csum = ~add16(add16(~orig_csum, ~16'h0800), 16'h0000);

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
            11'd9:  return 8'h01;                           // protocol = ICMP
            11'd10: return ip_csum[15:8];
            11'd11: return ip_csum[7:0];
            11'd12: return OUR_IP[31:24];
            11'd13: return OUR_IP[23:16];
            11'd14: return OUR_IP[15:8];
            11'd15: return OUR_IP[7:0];
            11'd16: return spa_q[31:24];
            11'd17: return spa_q[23:16];
            11'd18: return spa_q[15:8];
            11'd19: return spa_q[7:0];
            11'd20: return 8'h00;                           // ICMP type = echo reply
            11'd21: return 8'h00;                           // ICMP code
            11'd22: return new_csum[15:8];
            default: return new_csum[7:0];                  // 23
        endcase
    endfunction

    assign pl_valid = (state == SEND);
    assign pl_data  = in_tx_tail ? ram_q : hdr_byte(idx_tx);
    assign pl_last  = (state == SEND) && (idx_tx == total_reply - 11'd1);
    assign dst_mac  = sha_q;
    assign busy     = (state == SEND);

    //-------------------------------------------------------------------------
    // Control
    //-------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= CAPTURE;
            cnt       <= '0;
            wcnt      <= '0;
            tlen      <= '0;
            hit       <= 1'b1;
            sha       <= '0;
            spa       <= '0;
            ip_tot    <= '0;
            orig_csum <= '0;
            sha_q     <= '0;
            spa_q     <= '0;
            new_csum  <= '0;
            pending   <= 1'b0;
            sending   <= 1'b0;
            idx_tx    <= '0;
            raddr     <= '0;
        end else begin
            // ---- parse side ----
            if (capturing && take) begin
                cnt <= cnt + 11'd1;

                if (checked_offset && rd_data != want(cnt)) hit <= 1'b0;

                if (cnt >= 11'd6 && cnt <= 11'd11)
                    sha <= {sha[39:0], rd_data};
                if (cnt >= 11'd16 && cnt <= 11'd17)
                    ip_tot <= {ip_tot[7:0], rd_data};
                if (cnt >= 11'd26 && cnt <= 11'd29)
                    spa <= {spa[23:0], rd_data};
                if (cnt >= 11'd30 && cnt <= 11'd33 &&
                    rd_data != 8'((OUR_IP >> (8 * (11'd33 - cnt)))))
                    hit <= 1'b0;
                if (cnt == 11'd37 && ip_tot < 16'd28)
                    hit <= 1'b0;                     // claims less than a bare ICMP header
                if (cnt >= 11'd36 && cnt <= 11'd37)
                    orig_csum <= {orig_csum[7:0], rd_data};
                if (in_tail)
                    wcnt <= wcnt + 11'd1;

                if (rd_last) begin
                    if (hit && cnt >= 11'd37 && !sending) begin
                        pending  <= 1'b1;
                        // Total Length, not wcnt, marks the real end of
                        // data -- wcnt also counts Ethernet's zero-padding
                        // to 60 bytes, which is not part of the ping.
                        tlen     <= ip_tot[10:0] - 11'd24;
                        sha_q    <= sha;
                        spa_q    <= spa;
                        new_csum <= patched_csum;
                    end
                    cnt  <= '0;
                    wcnt <= '0;
                    hit  <= 1'b1;
                end
            end

            // ---- send side ----
            if (!sending && pending) begin
                sending <= 1'b1;
                pending <= 1'b0;
                idx_tx  <= '0;
                raddr   <= '0;
                state   <= SEND;
            end else if (state == SEND && advance) begin
                idx_tx <= idx_tx + 11'd1;
                if (idx_tx >= 11'd23)
                    raddr <= raddr + 11'd1;
                if (pl_last) begin
                    sending <= 1'b0;
                    state   <= CAPTURE;
                end
            end
        end
    end

endmodule
