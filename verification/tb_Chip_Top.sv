`timescale 1ns/1ps
//=============================================================================
// tb_Chip_Top.sv
//
// Full-chip black-box test: everything is driven/observed through the RMII
// pins only, exactly like real hardware -- Chip_Top's data_in/data_out are
// internal (looped straight to each other, see Chip_Top.sv), not testbench-
// reachable the way they are in tb_net_stack_tasks.sv.
//
// Requires the clk_wiz_0 Clocking Wizard IP (100 MHz -> 50 MHz) to be
// generated in Vivado's IP Catalog before this will elaborate -- Chip_Top
// references it as a black box. Same requirement as Chip_Top.sv itself.
//
// All RMII driving/sampling is synchronous to the DUT's internally
// generated 50 MHz clock (`dut.clk50`, a hierarchical reference) -- the TB
// has no 50 MHz clock of its own, and driving dibits off the 100 MHz board
// clock would send them at double speed.
//
// Tests:
//   1. ARP      -- who-has our IP -> reply checked byte-for-byte
//   2. ICMP     -- ping -> reply checked byte-for-byte
//   3. Loopback -- one UDP packet in -> same bytes come back addressed to
//                  the sender (Chip_Top.sv's data_out -> data_in stub)
//   4. Loopback, N payloads -- send_n_udp_payloads() sends a whole burst of
//      same-size UDP datagrams back-to-back and checks every reply, so you
//      can rehearse a real chunked transfer (e.g. a 256x256 image) in
//      simulation before trying anything on hardware. See the worked
//      example and the commented 256x256-sized call for how to scale it.
//   5. Ping edge cases   -- short (padded frame), odd length, large, max size
//   6. UDP short         -- 3-byte payload (padded frame both ways)
//   7. UDP multi-chunk   -- 1024 / 1025 / 1472 bytes -> split at MAX_CHUNK
//   8. Silence           -- frames the DUT must ignore: foreign ARP, foreign
//                           ping, wrong port, other MAC, bad CRC, unknown
//                           EtherType, IP options (+ frame_dropped checks)
//   9. Concurrent        -- ARP + ping + UDP back-to-back, replies any order
//  10. Two peers         -- back-to-back UDP from 2 IP/port pairs, each reply
//                           must go back to its own sender
//  11. Oversized frame   -- bigger than the 2 KB RX FIFO -> dropped, then a
//                           normal ping must still work
//  12. Truncated UDP     -- UDP length field bigger than the frame, then a
//                           normal UDP packet must still loop back correctly
//                           (kept last on purpose -- see the test comment)
//=============================================================================
module tb_Chip_Top;

    localparam logic [47:0] FPGA_MAC  = 48'h02_00_00_00_00_01;
    localparam logic [47:0] PC_MAC    = 48'h02_00_00_00_00_AA;
    localparam logic [31:0] FPGA_IP   = {8'd192, 8'd168, 8'd1, 8'd2};
    localparam logic [31:0] PC_IP     = {8'd192, 8'd168, 8'd1, 8'd1};
    localparam logic [15:0] FPGA_PORT = 16'd5000;
    localparam logic [15:0] PC_PORT   = 16'hC738;

    // Second "PC" for the two-peers test: same MAC (so the PC_MAC monitor
    // below still captures its replies), different IP and port.
    localparam logic [31:0] PC2_IP    = {8'd192, 8'd168, 8'd1, 8'd3};
    localparam logic [15:0] PC2_PORT  = 16'hC739;

    // Addresses that are NOT ours, for the silence tests
    localparam logic [47:0] OTHER_MAC = 48'h02_00_00_00_00_BB;
    localparam logic [31:0] OTHER_IP  = {8'd192, 8'd168, 8'd1, 8'd99};

    localparam int MAX_CHUNK = 1024;      // must match Chip_Top's MAX_CHUNK

    // Waveform-only label for which test is running -- add `state` to the
    // wave window (it shows the enum name). No effect on checking.
    typedef enum logic [3:0] {
        RESET_WAIT,       // PLL lock + PHY reset release
        ARP_RESPONSE,     // Test 1
        PING,             // Test 2
        UDP_SINGLE,       // Test 3
        DATA_TRANSFER,    // Test 4 (burst)
        PING_EDGE,        // Test 5
        UDP_SHORT,        // Test 6
        UDP_MULTI_CHUNK,  // Test 7
        SILENCE,          // Test 8
        CONCURRENT,       // Test 9
        TWO_PEERS,        // Test 10
        OVERSIZED,        // Test 11
        TRUNCATED_UDP,    // Test 12
        DONE
    } state_e;
    state_e state = RESET_WAIT;

    //-------------------------------------------------------------------------
    // DUT
    //-------------------------------------------------------------------------
    logic clk = 1'b0;
    always #5 clk = ~clk;                  // 100 MHz board oscillator

    logic       rst_n    = 1'b0;
    bit   [1:0] pc_txd    = '0;
    logic       pc_tx_en  = 1'b0;
    wire  [1:0] dut_txd;
    wire        dut_tx_en;
    wire        eth_refclk, eth_rstn;

    Chip_Top #(
        .PHY_RST_W  (8),             // short PHY reset for sim (hw default: 20)
        .MAC_ADDR   (FPGA_MAC),
        .OUR_IP     (FPGA_IP),
        .LISTEN_PORT(FPGA_PORT)
    ) dut (
        .clk         (clk),
        .rst_n       (rst_n),
        .rmii_rxd    (pc_txd),
        .rmii_crs_dv (pc_tx_en),
        .rmii_txd    (dut_txd),
        .rmii_tx_en  (dut_tx_en),
        .eth_refclk  (eth_refclk),
        .eth_rstn    (eth_rstn)
    );

    wire clk50 = dut.clk50;

    int errors = 0;

    //-------------------------------------------------------------------------
    // Monitor: a PC-configured rx_ethernet + udp_rx on the DUT's TX pins.
    //-------------------------------------------------------------------------
    logic [7:0]  m_rd_data;
    logic        m_rd_last, m_rd_valid, m_rd_ready;
    logic        m_dropped, m_reject;
    logic [7:0]  m_pay_data;
    logic        m_pay_valid, m_pay_last;
    logic [47:0] m_src_mac;
    logic [31:0] m_src_ip;
    logic [15:0] m_src_port;

    rx_ethernet #(.MAC_ADDR(PC_MAC)) u_mon_rx (
        .clk50         (clk50),
        .rst_n         (dut.sys_rst_n),
        .rmii_rxd      (dut_txd),
        .rmii_crs_dv   (dut_tx_en),
        .rd_data       (m_rd_data),
        .rd_last       (m_rd_last),
        .rd_valid      (m_rd_valid),
        .rd_ready      (m_rd_ready),
        .frame_dropped (m_dropped),
        .mac_reject    (m_reject)
    );

    udp_rx #(.LISTEN_PORT(PC_PORT)) u_mon_udp (
        .clk       (clk50),
        .rst_n     (dut.sys_rst_n),
        .rd_data   (m_rd_data),
        .rd_valid  (m_rd_valid),
        .rd_last   (m_rd_last),
        .rd_ready  (m_rd_ready),
        .pay_data  (m_pay_data),
        .pay_valid (m_pay_valid),
        .pay_last  (m_pay_last),
        .pay_ready (1'b1),
        .src_mac   (m_src_mac),
        .src_ip    (m_src_ip),
        .src_port  (m_src_port)
    );

    //-------------------------------------------------------------------------
    // Diagnostic logging: frame-level gap tracking on both RMII directions,
    // plus message/byte counters on net_stack's internal data_in/data_out
    // (hierarchical references into Chip_Top -- dut.data_in etc. are
    // Chip_Top's own internal wires, declared at its top level, not nested
    // inside u_net_stack). Logs only at frame/message boundaries, not per
    // byte, to keep the transcript readable.
    //-------------------------------------------------------------------------
    logic pc_tx_en_q, dut_tx_en_q;
    time  pc_fall_time    = 0;
    time  dut_fall_time   = 0;
    bit   pc_fell_once    = 1'b0;
    bit   dut_fell_once   = 1'b0;
    int   req_frame_cnt   = 0;
    int   reply_frame_cnt = 0;

    always @(posedge clk50) begin
        pc_tx_en_q  <= pc_tx_en;
        dut_tx_en_q <= dut_tx_en;

        if (pc_tx_en && !pc_tx_en_q) begin
            req_frame_cnt++;
            if (!pc_fell_once)
                $display("[%0t] REQ   #%0d rising  (first request, no prior gap)",
                         $time, req_frame_cnt);
            else
                $display("[%0t] REQ   #%0d rising  (idle before it: %0t = %0d clk50 cycles)",
                         $time, req_frame_cnt, $time - pc_fall_time, ($time - pc_fall_time) / 20);
        end
        if (!pc_tx_en && pc_tx_en_q) begin
            pc_fall_time = $time;
            pc_fell_once = 1'b1;
            $display("[%0t] REQ   #%0d falling", $time, req_frame_cnt);
        end

        if (dut_tx_en && !dut_tx_en_q) begin
            reply_frame_cnt++;
            if (!dut_fell_once)
                $display("[%0t] REPLY #%0d rising  (first reply, no prior gap)",
                         $time, reply_frame_cnt);
            else
                $display("[%0t] REPLY #%0d rising  (idle before it: %0t = %0d clk50 cycles)",
                         $time, reply_frame_cnt, $time - dut_fall_time, ($time - dut_fall_time) / 20);
        end
        if (!dut_tx_en && dut_tx_en_q) begin
            dut_fall_time = $time;
            dut_fell_once = 1'b1;
            $display("[%0t] REPLY #%0d falling", $time, reply_frame_cnt);
        end
    end

    int din_byte_cnt  = 0, din_msg_cnt  = 0;
    int dout_byte_cnt = 0, dout_msg_cnt = 0;

    always @(posedge clk50) begin
        if (dut.valid_in && dut.ready_in) begin
            if (din_byte_cnt == 0)
                $display("[%0t] DATA_IN  msg #%0d start", $time, din_msg_cnt);
            din_byte_cnt++;
            if (dut.last_in) begin
                $display("[%0t] DATA_IN  msg #%0d end, %0d bytes",
                         $time, din_msg_cnt, din_byte_cnt);
                din_msg_cnt++;
                din_byte_cnt = 0;
            end
        end

        if (dut.valid_out && dut.ready_out) begin
            if (dout_byte_cnt == 0)
                $display("[%0t] DATA_OUT msg #%0d start", $time, dout_msg_cnt);
            dout_byte_cnt++;
            if (dut.last_out) begin
                $display("[%0t] DATA_OUT msg #%0d end, %0d bytes",
                         $time, dout_msg_cnt, dout_byte_cnt);
                dout_msg_cnt++;
                dout_byte_cnt = 0;
            end
        end
    end

    //-------------------------------------------------------------------------
    // Byte-level helpers
    //-------------------------------------------------------------------------
    function automatic logic [31:0] crc32_byte
        (input logic [31:0] crc, input logic [7:0] data);
        logic [31:0] c;
        c = crc ^ {24'h0, data};
        for (int i = 0; i < 8; i++)
            c = c[0] ? (c >> 1) ^ 32'hEDB88320 : (c >> 1);
        return c;
    endfunction

    function automatic logic [15:0] ip_checksum(input logic [7:0] hdr[$]);
        int unsigned sum = 0;
        for (int i = 0; i < hdr.size(); i += 2)
            sum += {hdr[i], hdr[i+1]};
        while (sum > 32'h0000FFFF)
            sum = (sum & 32'h0000FFFF) + (sum >> 16);
        return ~sum[15:0];
    endfunction

    function automatic logic [15:0] internet_checksum(input logic [7:0] b[$]);
        logic [7:0]  bb[$];
        int unsigned sum = 0;
        bb = b;
        if (bb.size() % 2) bb.push_back(8'h00);
        for (int i = 0; i < bb.size(); i += 2)
            sum += {bb[i], bb[i+1]};
        while (sum > 32'h0000FFFF)
            sum = (sum & 32'h0000FFFF) + (sum >> 16);
        return ~sum[15:0];
    endfunction

    function automatic void push48(ref logic [7:0] q[$], input logic [47:0] v);
        for (int i = 0; i < 6; i++) q.push_back(8'(v >> (8*(5-i))));
    endfunction

    function automatic void push32(ref logic [7:0] q[$], input logic [31:0] v);
        for (int i = 0; i < 4; i++) q.push_back(8'(v >> (8*(3-i))));
    endfunction

    function automatic void str_to_bytes(output logic [7:0] q[$], input string s);
        q.delete();
        for (int i = 0; i < s.len(); i++) q.push_back(s.getc(i));
    endfunction

    //-------------------------------------------------------------------------
    // RMII driver primitives
    //-------------------------------------------------------------------------
    task automatic send_byte(input logic [7:0] b);
        for (int i = 0; i < 4; i++) begin
            pc_txd = b[2*i +: 2];
            @(posedge clk50);
        end
    endtask

    // bad_fcs = 1 flips the FCS so the DUT must drop the frame (CRC test)
    task automatic send_frame(input logic [7:0] frame[$], input bit bad_fcs = 1'b0);
        logic [31:0] crc = 32'hFFFFFFFF;
        logic [31:0] fcs;
        foreach (frame[i]) crc = crc32_byte(crc, frame[i]);
        fcs = ~crc;
        if (bad_fcs) fcs = ~fcs;
        pc_tx_en = 1'b1;
        repeat (2) @(posedge clk50);
        repeat (7) send_byte(8'h55);
        send_byte(8'hD5);
        foreach (frame[i]) send_byte(frame[i]);
        send_byte(fcs[7:0]);   send_byte(fcs[15:8]);
        send_byte(fcs[23:16]); send_byte(fcs[31:24]);
        pc_tx_en = 1'b0;
        pc_txd   = '0;
        repeat (12) @(posedge clk50);
    endtask

    task automatic send_eth_frame(
        input logic [47:0] dst_mac,
        input logic [47:0] src_mac,
        input logic [15:0] ethertype,
        input logic [7:0]  payload[$]);
        logic [7:0] f[$];
        f.delete();
        push48(f, dst_mac);
        push48(f, src_mac);
        f.push_back(ethertype[15:8]); f.push_back(ethertype[7:0]);
        foreach (payload[i]) f.push_back(payload[i]);
        while (f.size() < 60) f.push_back(8'h00);
        send_frame(f);
    endtask

    //-------------------------------------------------------------------------
    // ARP
    //-------------------------------------------------------------------------
    task automatic send_arp_request(
        input logic [47:0] sender_mac,
        input logic [31:0] sender_ip,
        input logic [31:0] target_ip,
        input logic [47:0] target_mac = 48'h0,
        input logic [47:0] dst_mac    = 48'hFF_FF_FF_FF_FF_FF);
        logic [7:0] payload[$];
        payload.delete();
        payload.push_back(8'h00); payload.push_back(8'h01);
        payload.push_back(8'h08); payload.push_back(8'h00);
        payload.push_back(8'h06); payload.push_back(8'h04);
        payload.push_back(8'h00); payload.push_back(8'h01);
        push48(payload, sender_mac);
        push32(payload, sender_ip);
        push48(payload, target_mac);
        push32(payload, target_ip);
        send_eth_frame(dst_mac, sender_mac, 16'h0806, payload);
    endtask

    function automatic void build_expected_arp_reply(
        output logic [7:0] f[$],
        input  logic [47:0] fpga_mac, input logic [31:0] fpga_ip,
        input  logic [47:0] requester_mac, input logic [31:0] requester_ip);
        f.delete();
        push48(f, requester_mac);
        push48(f, fpga_mac);
        f.push_back(8'h08); f.push_back(8'h06);
        f.push_back(8'h00); f.push_back(8'h01);
        f.push_back(8'h08); f.push_back(8'h00);
        f.push_back(8'h06); f.push_back(8'h04);
        f.push_back(8'h00); f.push_back(8'h02);
        push48(f, fpga_mac);
        push32(f, fpga_ip);
        push48(f, requester_mac);
        push32(f, requester_ip);
        while (f.size() < 60) f.push_back(8'h00);
    endfunction

    //-------------------------------------------------------------------------
    // UDP
    //-------------------------------------------------------------------------
    function automatic void build_udp_frame(
        output logic [7:0] f[$],
        input  logic [47:0] dst_mac,   input logic [47:0] src_mac,
        input  logic [31:0] src_ip,    input logic [31:0] dst_ip,
        input  logic [15:0] src_port,  input logic [15:0] dst_port,
        input  logic [7:0]  payload[$]);
        logic [7:0]  iph[$];
        logic [7:0]  ip_payload[$];
        logic [15:0] ip_total, udp_total, csum;
        ip_total  = 16'd28 + payload.size();
        udp_total = 16'd8  + payload.size();
        iph = '{8'h45, 8'h00, ip_total[15:8], ip_total[7:0],
                8'h00, 8'h01, 8'h00, 8'h00, 8'h40, 8'h11, 8'h00, 8'h00,
                src_ip[31:24], src_ip[23:16], src_ip[15:8], src_ip[7:0],
                dst_ip[31:24], dst_ip[23:16], dst_ip[15:8], dst_ip[7:0]};
        csum = ip_checksum(iph);
        iph[10] = csum[15:8]; iph[11] = csum[7:0];

        ip_payload.delete();
        foreach (iph[i]) ip_payload.push_back(iph[i]);
        ip_payload.push_back(src_port[15:8]); ip_payload.push_back(src_port[7:0]);
        ip_payload.push_back(dst_port[15:8]); ip_payload.push_back(dst_port[7:0]);
        ip_payload.push_back(udp_total[15:8]); ip_payload.push_back(udp_total[7:0]);
        ip_payload.push_back(8'h00); ip_payload.push_back(8'h00);   // UDP checksum
        foreach (payload[i]) ip_payload.push_back(payload[i]);

        f.delete();
        push48(f, dst_mac);
        push48(f, src_mac);
        f.push_back(8'h08); f.push_back(8'h00);
        foreach (ip_payload[i]) f.push_back(ip_payload[i]);
        while (f.size() < 60) f.push_back(8'h00);
    endfunction

    task automatic send_udp_frame(
        input logic [47:0] dst_mac,
        input logic [47:0] src_mac,
        input logic [31:0] src_ip,
        input logic [31:0] dst_ip,
        input logic [15:0] src_port,
        input logic [15:0] dst_port,
        input logic [7:0]  payload[$]);
        logic [7:0] f[$];
        build_udp_frame(f, dst_mac, src_mac, src_ip, dst_ip, src_port, dst_port, payload);
        send_frame(f);
    endtask

    //-------------------------------------------------------------------------
    // ICMP (ping)
    //-------------------------------------------------------------------------
    task automatic send_icmp_echo_request(
        input logic [47:0] dst_mac,
        input logic [47:0] src_mac,
        input logic [31:0] src_ip,
        input logic [31:0] dst_ip,
        input logic [15:0] id,
        input logic [15:0] seq,
        input logic [7:0]  payload[$]);
        logic [7:0]  icmp_msg[$];
        logic [7:0]  iph[$];
        logic [7:0]  ip_payload[$];
        logic [15:0] icmp_len, ip_total, icsum, ipcsum;
        icmp_len = 16'd8 + payload.size();
        ip_total = 16'd20 + icmp_len;

        icmp_msg.delete();
        icmp_msg.push_back(8'h08); icmp_msg.push_back(8'h00);
        icmp_msg.push_back(8'h00); icmp_msg.push_back(8'h00);
        icmp_msg.push_back(id[15:8]);  icmp_msg.push_back(id[7:0]);
        icmp_msg.push_back(seq[15:8]); icmp_msg.push_back(seq[7:0]);
        foreach (payload[i]) icmp_msg.push_back(payload[i]);
        icsum = internet_checksum(icmp_msg);
        icmp_msg[2] = icsum[15:8]; icmp_msg[3] = icsum[7:0];

        iph.delete();
        iph.push_back(8'h45); iph.push_back(8'h00);
        iph.push_back(ip_total[15:8]); iph.push_back(ip_total[7:0]);
        iph.push_back(8'h00); iph.push_back(8'h01);
        iph.push_back(8'h00); iph.push_back(8'h00);
        iph.push_back(8'h40); iph.push_back(8'h01);
        iph.push_back(8'h00); iph.push_back(8'h00);
        push32(iph, src_ip);
        push32(iph, dst_ip);
        ipcsum = internet_checksum(iph);
        iph[10] = ipcsum[15:8]; iph[11] = ipcsum[7:0];

        ip_payload.delete();
        foreach (iph[i])      ip_payload.push_back(iph[i]);
        foreach (icmp_msg[i]) ip_payload.push_back(icmp_msg[i]);

        send_eth_frame(dst_mac, src_mac, 16'h0800, ip_payload);
    endtask

    function automatic void build_expected_icmp_reply(
        output logic [7:0] f[$],
        input  logic [47:0] our_mac,       input logic [31:0] our_ip,
        input  logic [47:0] requester_mac, input logic [31:0] requester_ip,
        input  logic [15:0] id,            input logic [15:0] seq,
        input  logic [7:0]  payload[$]);
        logic [7:0]  icmp_msg[$];
        logic [7:0]  iph[$];
        logic [15:0] icmp_len, ip_total, icsum, ipcsum;
        icmp_len = 16'd8 + payload.size();
        ip_total = 16'd20 + icmp_len;

        icmp_msg.delete();
        icmp_msg.push_back(8'h00); icmp_msg.push_back(8'h00);
        icmp_msg.push_back(8'h00); icmp_msg.push_back(8'h00);
        icmp_msg.push_back(id[15:8]);  icmp_msg.push_back(id[7:0]);
        icmp_msg.push_back(seq[15:8]); icmp_msg.push_back(seq[7:0]);
        foreach (payload[i]) icmp_msg.push_back(payload[i]);
        icsum = internet_checksum(icmp_msg);
        icmp_msg[2] = icsum[15:8]; icmp_msg[3] = icsum[7:0];

        iph.delete();
        iph.push_back(8'h45); iph.push_back(8'h00);
        iph.push_back(ip_total[15:8]); iph.push_back(ip_total[7:0]);
        iph.push_back(8'h00); iph.push_back(8'h01);
        iph.push_back(8'h00); iph.push_back(8'h00);
        iph.push_back(8'h40); iph.push_back(8'h01);
        iph.push_back(8'h00); iph.push_back(8'h00);
        push32(iph, our_ip);
        push32(iph, requester_ip);
        ipcsum = internet_checksum(iph);
        iph[10] = ipcsum[15:8]; iph[11] = ipcsum[7:0];

        f.delete();
        push48(f, requester_mac);
        push48(f, our_mac);
        f.push_back(8'h08); f.push_back(8'h00);
        foreach (iph[i])      f.push_back(iph[i]);
        foreach (icmp_msg[i]) f.push_back(icmp_msg[i]);
        while (f.size() < 60) f.push_back(8'h00);
    endfunction

    //-------------------------------------------------------------------------
    // Loopback stress task: send `n` same-size UDP datagrams back-to-back,
    // then check `n` replies come back in order, byte-exact. Each chunk's
    // payload is a deterministic pattern (regenerated, not stored) so this
    // doesn't need a queue-of-queues -- swap the pattern-fill loop for real
    // pixel bytes later if you want to rehearse an actual image's data
    // rather than a synthetic one.
    //
    // Sizing for a real 256x256 image: at ~1020 payload bytes/packet
    // (matching scripts/test_1.py's chunk size), a 256x256 RGB image
    // (196608 bytes) is 193 chunks; RGB565 (131072 bytes, half the size)
    // is 97 chunks. See the commented call in the examples below.
    //-------------------------------------------------------------------------
    task automatic send_n_udp_payloads(
        input logic [47:0] dst_mac,  input logic [47:0] src_mac,
        input logic [31:0] src_ip,   input logic [31:0] dst_ip,
        input logic [15:0] src_port, input logic [15:0] dst_port,
        input int n, input int payload_len, input string name);
        logic [7:0] payload[$];

        for (int i = 0; i < n; i++) begin
            payload.delete();
            for (int b = 0; b < payload_len; b++)
                payload.push_back(8'(i + b));           // deterministic per chunk
            send_udp_frame(.dst_mac(dst_mac), .src_mac(src_mac),
                            .src_ip(src_ip), .dst_ip(dst_ip),
                            .src_port(src_port), .dst_port(dst_port),
                            .payload(payload));
        end

        for (int i = 0; i < n; i++) begin
            logic [7:0] exp[$];
            payload.delete();
            for (int b = 0; b < payload_len; b++)
                payload.push_back(8'(i + b));           // same pattern, regenerated
            build_udp_frame(exp, src_mac, dst_mac, dst_ip, src_ip,
                             dst_port, src_port, payload);
            expect_frame(exp, $sformatf("%s[%0d/%0d]", name, i, n - 1));
        end
    endtask

    //-------------------------------------------------------------------------
    // Monitors + checkers
    //-------------------------------------------------------------------------
    logic [7:0] fq[$];
    int frames_seen     = 0;
    int frame_byte_cnt  = 0;    // bytes seen since the last m_rd_last
    int frame_end_idx[$];       // fq.size() at each completed frame's boundary --
                                 // lets expect_frame() correctly split apart however
                                 // many frames piled up in fq before it last ran
                                 // (e.g. a whole burst completing while the TB was
                                 // still busy sending, not yet checking)
    int fq_consumed = 0;        // how much of fq the checker has already consumed

    always @(posedge clk50) begin
        if (m_rd_valid && m_rd_ready) begin
            fq.push_back(m_rd_data);
            frame_byte_cnt++;
            if (m_rd_last) begin
                frames_seen++;
                frame_end_idx.push_back(fq.size());
                $display("[%0t] MONITOR frames_seen -> %0d (%0d bytes in this frame)",
                         $time, frames_seen, frame_byte_cnt);
                frame_byte_cnt = 0;
            end
        end
    end

    // Blocks until at least one more completed frame is queued, then checks
    // the OLDEST unconsumed one byte-exact -- correct regardless of whether
    // that frame finished before this call even started (a burst of several
    // replies can complete while the TB is still busy sending the next
    // request; frame_end_idx remembers each boundary so nothing gets
    // misattributed to the wrong frame).
    typedef logic [7:0] byte_q_t[$];

    localparam int MAX_PRINT = 8;   // mismatching bytes printed per frame

    // Waits for the oldest unconsumed completed frame and hands back where it
    // sits in fq. ok = 0 on timeout (error already counted).
    task automatic wait_one_frame(input string name,
                                  output int start_idx, output int len, output bit ok);
        int guard = 0;
        ok = 1'b0;
        while (frame_end_idx.size() == 0) begin
            @(posedge clk50);
            if (++guard > 50000) begin
                errors++; $error("[%s] timeout: no frame from DUT", name);
                return;
            end
        end
        begin
            int end_idx = frame_end_idx.pop_front();
            start_idx   = fq_consumed;
            len         = end_idx - start_idx;
            fq_consumed = end_idx;
            ok          = 1'b1;
        end
    endtask

    function automatic bit fq_matches(input int start_idx, input int len, input byte_q_t e);
        if (len != e.size()) return 1'b0;
        foreach (e[i]) if (fq[start_idx + i] !== e[i]) return 1'b0;
        return 1'b1;
    endfunction

    task automatic expect_frame(input logic [7:0] exp[$], input string name);
        int start_idx, len, bad;
        bit ok;
        wait_one_frame(name, start_idx, len, ok);
        if (!ok) return;
        if (len != exp.size()) begin
            errors++;
            $error("[%s] got %0d bytes, expected %0d", name, len, exp.size());
        end else begin
            bad = 0;
            foreach (exp[i])
                if (fq[start_idx + i] !== exp[i]) begin
                    errors++;
                    if (bad < MAX_PRINT)
                        $error("[%s] byte %0d: got %02h, expected %02h",
                               name, i, fq[start_idx + i], exp[i]);
                    bad++;
                end
            if (bad > MAX_PRINT)
                $error("[%s] ... %0d more mismatching bytes not shown (%0d total)",
                       name, bad - MAX_PRINT, bad);
        end
        $display("[%0t] %s: DUT frame verified (%0d bytes)", $time, name, len);
    endtask

    // Checks the next exps.size() frames against exps in ANY order -- for
    // tests where several producers (ARP / ICMP / UDP) reply at once and the
    // arbiter decides who goes first.
    task automatic expect_frames_any_order(input byte_q_t exps[$], input string name);
        bit used[];
        used = new[exps.size()];
        for (int k = 0; k < exps.size(); k++) begin
            int  start_idx, len;
            bit  ok, found;
            wait_one_frame($sformatf("%s frame %0d", name, k), start_idx, len, ok);
            if (!ok) return;
            found = 1'b0;
            for (int j = 0; j < exps.size(); j++)
                if (!found && !used[j] && fq_matches(start_idx, len, exps[j])) begin
                    used[j] = 1'b1;
                    found   = 1'b1;
                    $display("[%0t] %s: frame %0d = expected reply #%0d (%0d bytes) verified",
                             $time, name, k, j, len);
                end
            if (!found) begin
                errors++;
                $error("[%s] frame %0d (%0d bytes) matches none of the expected replies",
                       name, k, len);
            end
        end
    endtask

    task automatic expect_no_frame(input string name);
        int f0 = frames_seen;
        repeat (2000) @(posedge clk50);
        if (frames_seen != f0) begin
            errors++;
            $error("[%s] DUT transmitted %0d frame(s) it should not have",
                   name, frames_seen - f0);
            // Consume the unexpected frame(s) so later checks stay aligned
            // (fq/frame_end_idx use absolute indices -- never delete fq).
            while (frame_end_idx.size() > 0)
                fq_consumed = frame_end_idx.pop_front();
        end else
            $display("[%0t] %s: silence, as expected", $time, name);
    endtask

    // frame_dropped / mac_reject pulse counters (Chip_Top internal debug nets)
    int drop_cnt = 0, reject_cnt = 0;
    always @(posedge clk50) begin
        if (dut.frame_dropped) drop_cnt++;
        if (dut.mac_reject)    reject_cnt++;
    end

    // Call with drop_cnt sampled BEFORE the frame was sent
    task automatic expect_dropped(input string name, input int drop0);
        if (drop_cnt == drop0) begin
            errors++;
            $error("[%s] expected a frame_dropped pulse, saw none", name);
        end else
            $display("[%0t] %s: frame_dropped pulsed, as expected", $time, name);
    endtask

    //-------------------------------------------------------------------------
    // Test helpers
    //-------------------------------------------------------------------------
    // Deterministic payload; the high bits are folded in so bytes 0 and 256
    // (or 0 and 1024) differ -- a repeated/misplaced chunk can't pass.
    function automatic void make_pattern(output logic [7:0] q[$], input int len);
        q.delete();
        for (int b = 0; b < len; b++) q.push_back(8'(b) ^ 8'(b >> 8));
    endfunction

    // One UDP packet in through the loopback; expects ceil(len/MAX_CHUNK)
    // reply frames, each carrying its slice of the payload, in order.
    task automatic udp_loopback_check(
        input int len, input string name,
        input logic [31:0] src_ip = PC_IP, input logic [15:0] src_port = PC_PORT);
        logic [7:0] p[$], slice[$], e[$];
        int n_chunks;
        make_pattern(p, len);
        send_udp_frame(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
                        .src_ip(src_ip), .dst_ip(FPGA_IP),
                        .src_port(src_port), .dst_port(FPGA_PORT), .payload(p));
        n_chunks = (len + MAX_CHUNK - 1) / MAX_CHUNK;
        for (int c = 0; c < n_chunks; c++) begin
            slice.delete();
            for (int b = c * MAX_CHUNK; b < len && b < (c + 1) * MAX_CHUNK; b++)
                slice.push_back(p[b]);
            build_udp_frame(e, PC_MAC, FPGA_MAC, FPGA_IP, src_ip,
                             FPGA_PORT, src_port, slice);
            expect_frame(e, $sformatf("%s chunk %0d/%0d (%0d B)",
                                      name, c, n_chunks - 1, slice.size()));
        end
    endtask

    task automatic ping_check(input int len, input string name);
        logic [7:0] p[$], e[$];
        make_pattern(p, len);
        send_icmp_echo_request(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
                                .src_ip(PC_IP), .dst_ip(FPGA_IP),
                                .id(16'h0002), .seq(16'(len)), .payload(p));
        build_expected_icmp_reply(e, FPGA_MAC, FPGA_IP, PC_MAC, PC_IP,
                                   16'h0002, 16'(len), p);
        expect_frame(e, name);
    endtask

    // Same as build_udp_frame, but with a 4-byte IP options field (IHL = 6).
    // The DUT only supports IHL = 5, so it must ignore this.
    function automatic void build_udp_frame_ipopts(
        output logic [7:0] g[$],
        input  logic [47:0] dst_mac,  input logic [47:0] src_mac,
        input  logic [31:0] src_ip,   input logic [31:0] dst_ip,
        input  logic [15:0] src_port, input logic [15:0] dst_port,
        input  logic [7:0]  payload[$]);
        logic [7:0]  f[$], iph[$];
        logic [15:0] tot, csum;
        build_udp_frame(f, dst_mac, src_mac, src_ip, dst_ip, src_port, dst_port, payload);
        for (int i = 14; i < 34; i++) iph.push_back(f[i]);
        iph.push_back(8'h01); iph.push_back(8'h01);           // NOP, NOP
        iph.push_back(8'h01); iph.push_back(8'h00);           // NOP, End of options
        iph[0] = 8'h46;                                        // IHL = 6
        tot    = {iph[2], iph[3]} + 16'd4;
        iph[2] = tot[15:8]; iph[3] = tot[7:0];
        iph[10] = 8'h00; iph[11] = 8'h00;
        csum    = ip_checksum(iph);
        iph[10] = csum[15:8]; iph[11] = csum[7:0];
        g.delete();
        for (int i = 0; i < 14; i++)       g.push_back(f[i]);
        foreach (iph[i])                   g.push_back(iph[i]);
        for (int i = 34; i < f.size(); i++) g.push_back(f[i]);
    endfunction

    //-------------------------------------------------------------------------
    // Tests
    //-------------------------------------------------------------------------
    logic [7:0] exp[$], app[$];

    initial begin
        state = RESET_WAIT;
        rst_n = 1'b0;
        // Wait for the PLL to lock and the PHY reset sequencer to release
        // eth_rstn -- the real hardware bring-up sequence, not a shortcut.
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
        wait (dut.locked === 1'b1);
        wait (eth_rstn === 1'b1);
        repeat (10) @(posedge clk50);

        //--- Test 1: ARP who-has our IP -----------------------------------
        state = ARP_RESPONSE;
        $display("--- Test 1: ARP who-has our IP ---");
        send_arp_request(.sender_mac(PC_MAC), .sender_ip(PC_IP), .target_ip(FPGA_IP));
        build_expected_arp_reply(exp, FPGA_MAC, FPGA_IP, PC_MAC, PC_IP);
        expect_frame(exp, "T1");

        //--- Test 2: ICMP echo (ping) --------------------------------------
        state = PING;
        $display("--- Test 2: ICMP echo (ping) ---");
        
        str_to_bytes(app, "abcdefghijklmnopqrstuvwabcdefghi");

        send_icmp_echo_request(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
                                .src_ip(PC_IP), .dst_ip(FPGA_IP),
                                .id(16'h0001), .seq(16'h0001), .payload(app));

        build_expected_icmp_reply(exp, FPGA_MAC, FPGA_IP, PC_MAC, PC_IP,
                                   16'h0001, 16'h0001, app);
        expect_frame(exp, "T2");

        //--- Test 3: loopback, one UDP packet -------------------------------
        state = UDP_SINGLE;
        $display("--- Test 3: UDP loopback (single packet) ---");
        str_to_bytes(app, "hello through the full chip");
        send_udp_frame(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
                        .src_ip(PC_IP), .dst_ip(FPGA_IP),
                        .src_port(PC_PORT), .dst_port(FPGA_PORT), .payload(app));
        build_udp_frame(exp, PC_MAC, FPGA_MAC, FPGA_IP, PC_IP,
                         FPGA_PORT, PC_PORT, app);
        expect_frame(exp, "T3");

        //--- Test 4: loopback, N payloads -----------------------------------
        // Small burst by default for a quick regression run. Swap in the
        // 256x256-image-sized call below (commented) when you're ready to
        // rehearse the real transfer size in simulation.
        state = DATA_TRANSFER;
        $display("--- Test 4: UDP loopback burst (N payloads) ---");
        send_n_udp_payloads(FPGA_MAC, PC_MAC, PC_IP, FPGA_IP,
                             PC_PORT, FPGA_PORT, 5, 64, "T4");

        // 256x256 RGB image, ~1020 payload bytes/packet (matches
        // scripts/test_1.py) -> 193 chunks. This will take a while in sim
        // (193 full-size frames each way) -- run it on its own, not folded
        // into every regression pass.
        // send_n_udp_payloads(FPGA_MAC, PC_MAC, PC_IP, FPGA_IP,
        //                      PC_PORT, FPGA_PORT, 193, 1020, "IMG256");

        //--- Test 5: ping edge cases ----------------------------------------
        state = PING_EDGE;
        $display("--- Test 5: ping edge cases ---");
        ping_check(0,    "T5a empty ping");          // ICMP header only, padded frame
        ping_check(4,    "T5b short ping");          // padded frame
        ping_check(5,    "T5c odd-length ping");
        ping_check(1000, "T5d large ping");
        ping_check(1472, "T5e max-size ping");       // 1514-byte frame (Ethernet max)

        //--- Test 6: short UDP (padded frames) ------------------------------
        state = UDP_SHORT;
        $display("--- Test 6: short UDP (padded frames) ---");
        udp_loopback_check(1, "T6a 1-byte UDP");
        udp_loopback_check(3, "T6b 3-byte UDP");

        //--- Test 7: UDP multi-chunk (split at MAX_CHUNK) -------------------
        // The loopback turns one received packet into one app message, and
        // app_udp_tx splits it at MAX_CHUNK. Edges: exactly one chunk, one
        // byte over (1-byte second chunk), and the largest UDP payload that
        // fits in one Ethernet frame. Uses this TB's offset-tracking monitor,
        // so a failure here is a real RTL problem, not the monitor.
        state = UDP_MULTI_CHUNK;
        $display("--- Test 7: UDP multi-chunk ---");
        udp_loopback_check(MAX_CHUNK - 1, "T7a MAX_CHUNK-1");
        udp_loopback_check(MAX_CHUNK,     "T7b MAX_CHUNK");
        udp_loopback_check(MAX_CHUNK + 1, "T7c MAX_CHUNK+1");
        udp_loopback_check(1472,          "T7d max UDP payload");

        //--- Test 8: frames the DUT must ignore -----------------------------
        state = SILENCE;
        $display("--- Test 8: silence (frames to ignore) ---");
        begin
            logic [7:0] f[$];
            int d0, r0;

            send_arp_request(.sender_mac(PC_MAC), .sender_ip(PC_IP), .target_ip(OTHER_IP));
            expect_no_frame("T8a ARP for another IP");

            str_to_bytes(app, "not for you");
            send_icmp_echo_request(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
                                    .src_ip(PC_IP), .dst_ip(OTHER_IP),
                                    .id(16'h0003), .seq(16'h0001), .payload(app));
            expect_no_frame("T8b ping to another IP");

            send_udp_frame(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
                            .src_ip(PC_IP), .dst_ip(FPGA_IP),
                            .src_port(PC_PORT), .dst_port(FPGA_PORT + 16'd1), .payload(app));
            expect_no_frame("T8c UDP to wrong port");

            d0 = drop_cnt; r0 = reject_cnt;
            build_udp_frame(f, OTHER_MAC, PC_MAC, PC_IP, FPGA_IP, PC_PORT, FPGA_PORT, app);
            send_frame(f);
            expect_no_frame("T8d UDP to another MAC");
            expect_dropped("T8d UDP to another MAC", d0);
            if (reject_cnt == r0) begin
                errors++; $error("[T8d] expected a mac_reject pulse, saw none");
            end

            d0 = drop_cnt;
            build_udp_frame(f, FPGA_MAC, PC_MAC, PC_IP, FPGA_IP, PC_PORT, FPGA_PORT, app);
            send_frame(f, 1'b1);                                  // corrupt FCS
            expect_no_frame("T8e UDP with bad CRC");
            expect_dropped("T8e UDP with bad CRC", d0);

            send_eth_frame(FPGA_MAC, PC_MAC, 16'h88B5, app);       // local experimental EtherType
            expect_no_frame("T8f unknown EtherType");

            build_udp_frame_ipopts(f, FPGA_MAC, PC_MAC, PC_IP, FPGA_IP,
                                    PC_PORT, FPGA_PORT, app);
            send_frame(f);
            expect_no_frame("T8g UDP with IP options");
        end

        //--- Test 9: ARP + ping + UDP back-to-back --------------------------
        // Sent without waiting in between, so replies can overlap at the TX
        // arbiter. All three must come out intact; order is not checked.
        state = CONCURRENT;
        $display("--- Test 9: concurrent ARP + ping + UDP ---");
        begin
            byte_q_t    exps[$];
            logic [7:0] e[$], ping_p[$], udp_p[$];
            str_to_bytes(ping_p, "concurrent ping payload");
            str_to_bytes(udp_p,  "concurrent udp payload");

            send_arp_request(.sender_mac(PC_MAC), .sender_ip(PC_IP), .target_ip(FPGA_IP));
            send_icmp_echo_request(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
                                    .src_ip(PC_IP), .dst_ip(FPGA_IP),
                                    .id(16'h0004), .seq(16'h0001), .payload(ping_p));
            send_udp_frame(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
                            .src_ip(PC_IP), .dst_ip(FPGA_IP),
                            .src_port(PC_PORT), .dst_port(FPGA_PORT), .payload(udp_p));

            exps.delete();
            build_expected_arp_reply(e, FPGA_MAC, FPGA_IP, PC_MAC, PC_IP);
            exps.push_back(e);
            build_expected_icmp_reply(e, FPGA_MAC, FPGA_IP, PC_MAC, PC_IP,
                                       16'h0004, 16'h0001, ping_p);
            exps.push_back(e);
            build_udp_frame(e, PC_MAC, FPGA_MAC, FPGA_IP, PC_IP, FPGA_PORT, PC_PORT, udp_p);
            exps.push_back(e);
            expect_frames_any_order(exps, "T9");
        end

        //--- Test 10: two peers back-to-back --------------------------------
        // Each reply must go back to its own sender's IP/port -- checks that
        // the destination is latched per message, not read live.
        state = TWO_PEERS;
        $display("--- Test 10: two peers back-to-back ---");
        begin
            logic [7:0] p1[$], p2[$], e[$];
            str_to_bytes(p1, "from peer one");
            str_to_bytes(p2, "from peer two, a bit longer");
            send_udp_frame(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
                            .src_ip(PC_IP), .dst_ip(FPGA_IP),
                            .src_port(PC_PORT), .dst_port(FPGA_PORT), .payload(p1));
            send_udp_frame(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
                            .src_ip(PC2_IP), .dst_ip(FPGA_IP),
                            .src_port(PC2_PORT), .dst_port(FPGA_PORT), .payload(p2));
            build_udp_frame(e, PC_MAC, FPGA_MAC, FPGA_IP, PC_IP,  FPGA_PORT, PC_PORT,  p1);
            expect_frame(e, "T10 reply to peer 1");
            build_udp_frame(e, PC_MAC, FPGA_MAC, FPGA_IP, PC2_IP, FPGA_PORT, PC2_PORT, p2);
            expect_frame(e, "T10 reply to peer 2");
        end

        //--- Test 11: oversized frame (> 2 KB RX FIFO) ----------------------
        state = OVERSIZED;
        $display("--- Test 11: oversized frame ---");
        begin
            logic [7:0] f[$], p[$];
            int d0;
            make_pattern(p, 2100);                    // 2142-byte frame
            d0 = drop_cnt;
            build_udp_frame(f, FPGA_MAC, PC_MAC, PC_IP, FPGA_IP, PC_PORT, FPGA_PORT, p);
            send_frame(f);
            expect_no_frame("T11a oversized UDP frame");
            expect_dropped("T11a oversized UDP frame", d0);
            ping_check(32, "T11b ping after oversized frame");
        end

        //--- Test 12: UDP length field bigger than the frame ----------------
        // Kept LAST on purpose. Originally udp_rx never raised pay_last when
        // a frame ended before the UDP length said it should, so the loopback
        // was left holding an unfinished message and the NEXT reply came out
        // with the truncated bytes glued to its front. udp_rx now:
        //   - drops a packet whose UDP length doesn't fit in the IP total
        //     length, before any byte reaches the app (T12a: silence)
        //   - if headers agree but the frame is still too short, ends the
        //     message at the end of the frame (T12c: short reply with the
        //     bytes that really arrived)
        // T12b / T12d check the next normal packet comes back clean.
        state = TRUNCATED_UDP;
        $display("--- Test 12: truncated UDP (length field > frame) ---");
        begin
            logic [7:0]  f[$], p[$], e[$], iph[$];
            logic [15:0] csum;
            make_pattern(p, 20);

            // a) UDP length 100, IP total length still 48 -> inconsistent
            build_udp_frame(f, FPGA_MAC, PC_MAC, PC_IP, FPGA_IP, PC_PORT, FPGA_PORT, p);
            f[38] = 8'h00; f[39] = 8'd100;
            send_frame(f);
            expect_no_frame("T12a UDP length > IP length");
            udp_loopback_check(27, "T12b normal UDP after T12a");

            // c) IP total 120 and UDP length 100 agree, but only 20 payload
            //    bytes are in the frame
            build_udp_frame(f, FPGA_MAC, PC_MAC, PC_IP, FPGA_IP, PC_PORT, FPGA_PORT, p);
            f[16] = 8'h00; f[17] = 8'd120;            // IP total length
            f[38] = 8'h00; f[39] = 8'd100;            // UDP length
            iph.delete();
            for (int i = 14; i < 34; i++) iph.push_back(f[i]);
            iph[10] = 8'h00; iph[11] = 8'h00;
            csum = ip_checksum(iph);
            f[24] = csum[15:8]; f[25] = csum[7:0];    // fix IP header checksum
            send_frame(f);
            build_udp_frame(e, PC_MAC, FPGA_MAC, FPGA_IP, PC_IP, FPGA_PORT, PC_PORT, p);
            expect_frame(e, "T12c frame shorter than headers say");
            udp_loopback_check(27, "T12d normal UDP after T12c");
        end

        //=====================================================================
        // >>> YOUR TESTS GO HERE <<<
        //=====================================================================

        repeat (20) @(posedge clk50);
        state = DONE;
        $display("frame_dropped pulses: %0d, mac_reject pulses: %0d", drop_cnt, reject_cnt);
        if (errors == 0) $display("ALL TESTS PASSED");
        else             $display("%0d ERROR(S)", errors);

        $finish;
    end

endmodule
