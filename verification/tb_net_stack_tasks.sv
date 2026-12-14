`timescale 1ns/1ps
//=============================================================================
// tb_net_stack_tasks.sv
//
// Task library for driving net_stack: build/send an arbitrary Ethernet
// frame (random[header-agnostic] payload, any dst/src MAC), an ARP
// request, a UDP packet, or an ICMP echo request (ping) -- net_stack's
// three parsed traffic types -- plus driving/observing the app_data and
// pay_data streaming interfaces directly (net_stack no longer auto-echoes
// UDP traffic; a real reply now requires an explicit app_data stream, same
// as a real image-processing application sitting above net_stack would
// do). A PC-side rx_ethernet + udp_rx pair monitors whatever the DUT
// transmits on RMII.
//
// The initial block below has worked examples (one per task) and stops.
// Add your own tests after the "YOUR TESTS GO HERE" marker, calling the
// same tasks with whatever addresses/sizes you need.
//=============================================================================
module tb_net_stack_tasks;

    // Default addressing for the examples -- tasks below take dst/src
    // MAC, IP and port as arguments, so nothing stops you from using
    // different values in your own tests.
    localparam logic [47:0] FPGA_MAC  = 48'h02_00_00_00_00_01;
    localparam logic [31:0] FPGA_IP   = {8'd192, 8'd168, 8'd1, 8'd2};
    localparam logic [15:0] FPGA_PORT = 16'd5000;
    localparam logic [47:0] PC_MAC    = 48'h02_00_00_00_00_AA;
    localparam logic [31:0] PC_IP     = {8'd192, 8'd168, 8'd1, 8'd1};
    localparam logic [15:0] PC_PORT   = 16'hC738;

    logic clk50 = 1'b0;
    logic rst_n = 1'b0;
    always #10 clk50 = ~clk50;             // 50 MHz

    //-------------------------------------------------------------------------
    // DUT
    //-------------------------------------------------------------------------
    bit   [1:0] pc_txd   = '0;
    logic       pc_tx_en = 1'b0;
    bit   [1:0] dut_txd;
    logic       dut_tx_en;

    // Application stream OUT (decoded UDP payload, for "the app")
    logic [7:0]  dpay_data;
    logic        dpay_valid, dpay_last;
    logic        dpay_ready = 1'b1;          // app always accepts, unless a test says otherwise
    logic [47:0] dpeer_mac;
    logic [31:0] dpeer_ip;
    logic [15:0] dpeer_port;

    // Application stream IN (raw bytes from "the app", to be sent as UDP)
    logic [7:0]  dapp_data  = '0;
    logic        dapp_valid = 1'b0;
    logic        dapp_last  = 1'b0;
    logic        dapp_ready;
    logic [47:0] dapp_dst_mac  = '0;   // destination for data_in -- app's job to set
    logic [31:0] dapp_dst_ip   = '0;
    logic [15:0] dapp_dst_port = '0;

    logic       frame_dropped, mac_reject, app_busy, icmp_busy;

    net_stack #(
        .MAC_ADDR   (FPGA_MAC),
        .OUR_IP     (FPGA_IP),
        .LISTEN_PORT(FPGA_PORT),
        .MAX_CHUNK  (1024)
    ) dut (
        .clk50         (clk50),
        .rst_n         (rst_n),
        .rmii_rxd      (pc_txd),
        .rmii_crs_dv   (pc_tx_en),
        .rmii_txd      (dut_txd),
        .rmii_tx_en    (dut_tx_en),
        .data_in       (dapp_data),
        .valid_in      (dapp_valid),
        .last_in       (dapp_last),
        .ready_in      (dapp_ready),
        .dst_mac_in    (dapp_dst_mac),
        .dst_ip_in     (dapp_dst_ip),
        .dst_port_in   (dapp_dst_port),
        .data_out      (dpay_data),
        .valid_out     (dpay_valid),
        .last_out      (dpay_last),
        .ready_out     (dpay_ready),
        .peer_mac      (dpeer_mac),
        .peer_ip       (dpeer_ip),
        .peer_port     (dpeer_port),
        .frame_dropped (frame_dropped),
        .mac_reject    (mac_reject),
        .app_busy      (app_busy),
        .icmp_busy     (icmp_busy)
    );

    //-------------------------------------------------------------------------
    // Monitor: a PC-configured rx_ethernet + udp_rx on the DUT's TX pins.
    // rx_ethernet is opened on PC_MAC -- change it if your own tests target
    // traffic addressed to a different "PC" MAC.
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
        .rst_n         (rst_n),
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
        .rst_n     (rst_n),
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

    int errors = 0;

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

    // Internet checksum (RFC 1071) over an arbitrary-length byte queue --
    // same algorithm as ip_checksum() but pads an odd-length message with a
    // trailing zero byte, which the ICMP message (header + variable data)
    // needs and a fixed 20-byte IP header never does.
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

    // Drives one already-built frame (dst/src/type/payload, no FCS) onto
    // the RMII pins: preamble, SFD, frame bytes, then the computed FCS.
    task automatic send_frame(input logic [7:0] frame[$]);
        logic [31:0] crc = 32'hFFFFFFFF;
        logic [31:0] fcs;
        foreach (frame[i]) crc = crc32_byte(crc, frame[i]);
        fcs = ~crc;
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

    //-------------------------------------------------------------------------
    // Application stream (app_data/app_valid/app_last/app_ready) driver --
    // a real valid/ready handshake, not RMII. Waits for dapp_ready to be
    // high (checked *before* crossing the edge, so there's no race between
    // "is this byte accepted" and "did state change because of it") before
    // crossing exactly the one clock edge that performs the transfer.
    //-------------------------------------------------------------------------
    task automatic app_send_byte(input logic [7:0] b, input bit last);
        dapp_data  = b;
        dapp_last  = last;
        dapp_valid = 1'b1;
        while (!dapp_ready) @(posedge clk50);
        @(posedge clk50);          // this edge performs the transfer
        dapp_valid = 1'b0;
        dapp_last  = 1'b0;
    endtask

    // Sets the destination for this message (sampled by app_udp_tx on the
    // first byte, held for the whole message -- same thing a real app would
    // do with its own saved copy of peer_mac/peer_ip/peer_port), then
    // streams the bytes.
    task automatic app_send_bytes(
        input logic [47:0] dst_mac,
        input logic [31:0] dst_ip,
        input logic [15:0] dst_port,
        input logic [7:0]  data[$]);
        dapp_dst_mac  = dst_mac;
        dapp_dst_ip   = dst_ip;
        dapp_dst_port = dst_port;
        foreach (data[i])
            app_send_byte(data[i], (i == data.size() - 1));
    endtask

    //-------------------------------------------------------------------------
    // Task: build an arbitrary Ethernet frame (header + given payload) and
    // send it. Pads to the 60-byte minimum like eth_frame_tx expects.
    //-------------------------------------------------------------------------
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
    // Task: random payload of a given size, any dst/src MAC, any EtherType.
    //-------------------------------------------------------------------------
    task automatic send_random_frame(
        input logic [47:0] dst_mac,
        input logic [47:0] src_mac,
        input logic [15:0] ethertype,
        input int          payload_len);
        logic [7:0] payload[$];
        payload.delete();
        for (int i = 0; i < payload_len; i++)
            payload.push_back(8'($urandom_range(0, 255)));
        send_eth_frame(dst_mac, src_mac, ethertype, payload);
    endtask

    //-------------------------------------------------------------------------
    // Task: ARP "who-has target_ip" request. target_mac defaults to unknown
    // (THA = 0) and dst_mac defaults to broadcast, matching a real request;
    // override either to build a (non-standard) unicast request.
    //-------------------------------------------------------------------------
    task automatic send_arp_request(
        input logic [47:0] sender_mac,
        input logic [31:0] sender_ip,
        input logic [31:0] target_ip,
        input logic [47:0] target_mac = 48'h0,
        input logic [47:0] dst_mac    = 48'hFF_FF_FF_FF_FF_FF);
        logic [7:0] payload[$];
        payload.delete();
        payload.push_back(8'h00); payload.push_back(8'h01);   // HTYPE
        payload.push_back(8'h08); payload.push_back(8'h00);   // PTYPE
        payload.push_back(8'h06); payload.push_back(8'h04);   // HLEN/PLEN
        payload.push_back(8'h00); payload.push_back(8'h01);   // OPER = request
        push48(payload, sender_mac);
        push32(payload, sender_ip);
        push48(payload, target_mac);
        push32(payload, target_ip);
        send_eth_frame(dst_mac, sender_mac, 16'h0806, payload);
    endtask

    // Not a task (no timing) -- builds the ARP reply net_stack is expected
    // to send back, for use with expect_frame() in a test.
    function automatic void build_expected_arp_reply(
        output logic [7:0] f[$],
        input  logic [47:0] fpga_mac, input logic [31:0] fpga_ip,
        input  logic [47:0] requester_mac, input logic [31:0] requester_ip);
        f.delete();
        push48(f, requester_mac);                             // DA = the asker
        push48(f, fpga_mac);                                  // SA = us
        f.push_back(8'h08); f.push_back(8'h06);
        f.push_back(8'h00); f.push_back(8'h01);
        f.push_back(8'h08); f.push_back(8'h00);
        f.push_back(8'h06); f.push_back(8'h04);
        f.push_back(8'h00); f.push_back(8'h02);               // OPER = reply
        push48(f, fpga_mac);                                  // SHA = us
        push32(f, fpga_ip);                                   // SPA = our IP
        push48(f, requester_mac);                             // THA = them
        push32(f, requester_ip);                              // TPA = their IP
        while (f.size() < 60) f.push_back(8'h00);
    endfunction

    //-------------------------------------------------------------------------
    // Not a task (no timing) -- builds a full UDP/IP/Ethernet frame
    // (checksum filled in, padded to 60 bytes). Used both to actually send
    // one (send_udp_frame) and to build an expected frame for expect_frame()
    // -- e.g. checking one of app_udp_tx's chunked replies.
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

    // Task: actually send a UDP packet built the same way. UDP checksum is
    // left 0 (disabled), same as a real host is allowed to do over IPv4.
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

    // Convenience wrapper: random payload of a given size instead of a
    // caller-supplied queue.
    task automatic send_random_udp(
        input logic [47:0] dst_mac,
        input logic [47:0] src_mac,
        input logic [31:0] src_ip,
        input logic [31:0] dst_ip,
        input logic [15:0] src_port,
        input logic [15:0] dst_port,
        input int          payload_len);
        logic [7:0] payload[$];
        payload.delete();
        for (int i = 0; i < payload_len; i++)
            payload.push_back(8'($urandom_range(0, 255)));
        send_udp_frame(dst_mac, src_mac, src_ip, dst_ip, src_port, dst_port, payload);
    endtask

    //-------------------------------------------------------------------------
    // Task: ICMP echo request (ping). Builds IP + ICMP headers (checksums
    // computed from scratch -- independent of how the DUT patches its own),
    // then sends it as a normal Ethernet frame.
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
        icmp_msg.push_back(8'h08); icmp_msg.push_back(8'h00);   // type=8 (echo request), code=0
        icmp_msg.push_back(8'h00); icmp_msg.push_back(8'h00);   // checksum placeholder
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
        iph.push_back(8'h40); iph.push_back(8'h01);             // TTL=64, protocol=ICMP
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

    // Convenience wrapper: random ping data of a given size.
    task automatic send_random_icmp_echo(
        input logic [47:0] dst_mac,
        input logic [47:0] src_mac,
        input logic [31:0] src_ip,
        input logic [31:0] dst_ip,
        input logic [15:0] id,
        input logic [15:0] seq,
        input int          payload_len);
        logic [7:0] payload[$];
        payload.delete();
        for (int i = 0; i < payload_len; i++)
            payload.push_back(8'($urandom_range(0, 255)));
        send_icmp_echo_request(dst_mac, src_mac, src_ip, dst_ip, id, seq, payload);
    endtask

    // Not a task (no timing) -- builds the ICMP echo reply net_stack is
    // expected to send back, for use with expect_frame() in a test.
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
        icmp_msg.push_back(8'h00); icmp_msg.push_back(8'h00);   // type=0 (echo reply), code=0
        icmp_msg.push_back(8'h00); icmp_msg.push_back(8'h00);   // checksum placeholder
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
    // Monitors: capture whatever the DUT transmits, at frame level and
    // payload level.
    //-------------------------------------------------------------------------
    logic [7:0] fq[$];
    int frames_seen = 0;
    always @(posedge clk50) begin
        if (m_rd_valid && m_rd_ready) begin
            fq.push_back(m_rd_data);
            if (m_rd_last) frames_seen++;
        end
    end

    logic [7:0] pq[$];
    int replies = 0;
    always @(posedge clk50) begin
        if (m_pay_valid) begin
            pq.push_back(m_pay_data);
            if (m_pay_last) replies++;
        end
    end

    // Application stream OUT monitor -- the DUT's own pay_* port, i.e.
    // what "the app" would see for a UDP packet addressed to FPGA_PORT.
    logic [7:0] appq[$];
    int app_rx_msgs = 0;
    always @(posedge clk50) begin
        if (dpay_valid && dpay_ready) begin
            appq.push_back(dpay_data);
            if (dpay_last) app_rx_msgs++;
        end
    end

    // Blocks until the next DUT frame completes, then compares it byte-for-byte.
    task automatic expect_frame(input logic [7:0] exp[$], input string name);
        int target = frames_seen;
        int guard  = 0;
        while (frames_seen == target) begin
            @(posedge clk50);
            if (++guard > 50000) begin
                errors++; $error("[%s] timeout: no frame from DUT", name);
                return;
            end
        end
        if (fq.size() != exp.size()) begin
            errors++;
            $error("[%s] got %0d bytes, expected %0d", name, fq.size(), exp.size());
        end else
            foreach (exp[i])
                if (fq[i] !== exp[i]) begin
                    errors++;
                    $error("[%s] byte %0d: got %02h, expected %02h",
                           name, i, fq[i], exp[i]);
                end
        $display("[%0t] %s: DUT frame verified (%0d bytes)", $time, name, fq.size());
        fq.delete();
    endtask

    // Blocks until the next DUT payload (e.g. an echo) completes, then
    // compares it byte-for-byte.
    task automatic expect_payload(input logic [7:0] exp[$], input string name);
        int target = replies;
        int guard  = 0;
        while (replies == target) begin
            @(posedge clk50);
            if (++guard > 50000) begin
                errors++; $error("[%s] timeout: no payload from DUT", name);
                return;
            end
        end
        if (pq.size() != exp.size()) begin
            errors++;
            $error("[%s] got %0d bytes, expected %0d", name, pq.size(), exp.size());
        end else
            foreach (exp[i])
                if (pq[i] !== exp[i]) begin
                    errors++;
                    $error("[%s] byte %0d: got %02h, expected %02h",
                           name, i, pq[i], exp[i]);
                end
        $display("[%0t] %s: payload verified (%0d bytes)", $time, name, pq.size());
        pq.delete();
        fq.delete();      // the same frame also passed the frame monitor
    endtask

    // Blocks until the next message completes on the DUT's app_rx stream
    // (pay_data/valid/last), then compares it byte-for-byte -- checks what
    // "the app" would actually receive for a UDP packet to FPGA_PORT.
    task automatic expect_app_payload(input logic [7:0] exp[$], input string name);
        int target = app_rx_msgs;
        int guard  = 0;
        while (app_rx_msgs == target) begin
            @(posedge clk50);
            if (++guard > 50000) begin
                errors++; $error("[%s] timeout: no app_rx payload from DUT", name);
                return;
            end
        end
        if (appq.size() != exp.size()) begin
            errors++;
            $error("[%s] got %0d bytes, expected %0d", name, appq.size(), exp.size());
        end else
            foreach (exp[i])
                if (appq[i] !== exp[i]) begin
                    errors++;
                    $error("[%s] byte %0d: got %02h, expected %02h",
                           name, i, appq[i], exp[i]);
                end
        $display("[%0t] %s: app_rx payload verified (%0d bytes)", $time, name, appq.size());
        appq.delete();
    endtask

    task automatic expect_no_frame(input string name);
        int f0 = frames_seen;
        repeat (2000) @(posedge clk50);
        if (frames_seen != f0) begin
            errors++;
            $error("[%s] DUT transmitted a frame it should not have", name);
            fq.delete();
        end else
            $display("[%0t] %s: silence, as expected", $time, name);
    endtask

    //-------------------------------------------------------------------------
    // Examples -- one per task. Add your own tests after the marker below.
    //-------------------------------------------------------------------------
    logic [7:0] exp[$], app[$];

    initial begin
        repeat (5) @(posedge clk50);
        rst_n = 1'b1;
        repeat (10) @(posedge clk50);

        // //--- Example 1: send_random_frame() -----------------------------------
        // // Random EtherType net_stack doesn't parse -> both parsers bail,
        // // nothing reaches tx_mux2. Good smoke test for "garbage in, silence
        // // out", and a template for fuzzing frame sizes/addresses.
  
        // $display("--- Example 1: random frame, unknown EtherType ---");
        // send_random_frame(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
        //                    .ethertype(16'h1234), .payload_len(100));
        // expect_no_frame("EX1");

        // //--- Example 2: send_arp_request() + expect_frame() -------------------
        // $display("--- Example 2: ARP who-has our IP ---");
        // send_arp_request(.sender_mac(PC_MAC), .sender_ip(PC_IP), .target_ip(FPGA_IP));
        // build_expected_arp_reply(exp, FPGA_MAC, FPGA_IP, PC_MAC, PC_IP);
        // expect_frame(exp, "EX2");

        //--- Example 3: send_udp_frame() + expect_app_payload() ----------------
        // net_stack no longer auto-echoes UDP traffic (that was udp_echo,
        // now replaced by the generic app interface) -- this checks that a
        // UDP packet to FPGA_PORT correctly reaches "the app" on
        // pay_data/pay_valid/pay_last, with the right peer identity latched.
        $display("--- Example 3: app stream OUT (UDP payload -> app) ---");
        str_to_bytes(app, "hello from the task library");
        send_udp_frame(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
                        .src_ip(PC_IP), .dst_ip(FPGA_IP),
                        .src_port(PC_PORT), .dst_port(FPGA_PORT), .payload(app));
        expect_app_payload(app, "EX3");
        if (dpeer_mac !== PC_MAC || dpeer_ip !== PC_IP || dpeer_port !== PC_PORT) begin
            errors++;
            $error("[EX3] peer identity wrong: got %012h/%08h/%04h, expected %012h/%08h/%04h",
                   dpeer_mac, dpeer_ip, dpeer_port, PC_MAC, PC_IP, PC_PORT);
        end

        // //--- Example 4: send_icmp_echo_request() + expect_frame() --------------
        // $display("--- Example 4: ICMP echo (ping) ---");
        // str_to_bytes(app, "abcdefghijklmnopqrstuvwabcdefghi");   // typical ping payload
        // send_icmp_echo_request(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
        //                         .src_ip(PC_IP), .dst_ip(FPGA_IP),
        //                         .id(16'h0001), .seq(16'h0001), .payload(app));
        // build_expected_icmp_reply(exp, FPGA_MAC, FPGA_IP, PC_MAC, PC_IP,
        //                            16'h0001, 16'h0001, app);
        // expect_frame(exp, "EX4");

        // //--- Example 5: short ping -> reply must not echo back the ---------
        // //--- Ethernet zero-padding that trails a sub-60-byte frame. --------
        // $display("--- Example 5: short ping (padded frame) ---");
        // str_to_bytes(app, "hi");                                // 2 bytes of data
        // send_icmp_echo_request(.dst_mac(FPGA_MAC), .src_mac(PC_MAC),
        //                         .src_ip(PC_IP), .dst_ip(FPGA_IP),
        //                         .id(16'h0002), .seq(16'h0001), .payload(app));
        // build_expected_icmp_reply(exp, FPGA_MAC, FPGA_IP, PC_MAC, PC_IP,
        //                            16'h0002, 16'h0001, app);
        // expect_frame(exp, "EX5");

        // //--- Example 6: app stream IN (app_data -> UDP reply) ------------------
        // // Simulates "the app" replying to whoever it last heard from (EX3's
        // // sender, still latched): stream raw bytes into app_data/app_valid/
        // // app_last and check a UDP datagram comes out addressed back to
        // // that same peer. No MAC/IP/UDP building on the app side at all.
        
        // $display("--- Example 6: app stream IN -> UDP reply ---");
        // str_to_bytes(app, "processed image result");
        // app_send_bytes(PC_MAC, PC_IP, PC_PORT, app);
        // build_udp_frame(exp, PC_MAC, FPGA_MAC, FPGA_IP, PC_IP,
        //                  FPGA_PORT, PC_PORT, app);
        // expect_frame(exp, "EX6");

        //--- Example 7: app stream IN, bigger than MAX_CHUNK (1024) -----------
        // One long app_last-terminated message must come out as multiple
        // back-to-back UDP datagrams, all to the same peer -- app_udp_tx's
        // automatic chunking.
        $display("--- Example 7: app stream IN, multi-chunk ---");
        begin
            logic [7:0] big[$], chunk1[$], chunk2[$];
            int unsigned total_len = 1800;                    // > MAX_CHUNK
            big.delete();
            for (int i = 0; i < total_len; i++)
                big.push_back(8'(i));                         // 0,1,2,...,wrapping
            app_send_bytes(PC_MAC, PC_IP, PC_PORT, big);

            chunk1 = big[0:1023];
            chunk2 = big[1024:total_len-1];
            build_udp_frame(exp, PC_MAC, FPGA_MAC, FPGA_IP, PC_IP,
                             FPGA_PORT, PC_PORT, chunk1);
            expect_frame(exp, "EX7a");
            build_udp_frame(exp, PC_MAC, FPGA_MAC, FPGA_IP, PC_IP,
                             FPGA_PORT, PC_PORT, chunk2);
            expect_frame(exp, "EX7b");
        end

        repeat (20) @(posedge clk50);
        if (errors == 0) $display("ALL EXAMPLES PASSED");
        else             $display("%0d ERROR(S)", errors);

        //=====================================================================
        // >>> YOUR TESTS GO HERE <<<
        //
        // A few ideas, using the tasks above:
        //   send_random_udp(FPGA_MAC, PC_MAC, PC_IP, FPGA_IP,
        //                    PC_PORT, FPGA_PORT, 512);   // big random echo
        //   send_arp_request(PC_MAC, PC_IP, 32'hC0A80163); // foreign IP -> expect_no_frame
        //   send_random_frame(FPGA_MAC, PC_MAC, 16'h0800, 40); // malformed IP packet
        //   send_random_icmp_echo(FPGA_MAC, PC_MAC, PC_IP, FPGA_IP,
        //                          16'h0002, 16'h0001, 56);     // bigger ping
        //=====================================================================

        $finish;
    end

endmodule
