


# Ethernet IP Core Project


## Architecture
![alt text](documentation/architecture.png)
## Specifications

A small network stack in hardware (no CPU) for the Nexys A7-100T onboard Ethernet.
On the network it looks like a simple device with its own MAC and IP address: it
answers ARP and ping by itself, and passes UDP data to and from your FPGA logic.
Main use: an FPGA "processing slave" on a local network -- a PC sends it data over
UDP, the FPGA processes it and sends the result back.

### Network setup

- **Local network (LAN) only.** Connect it to a switch or directly to a PC.
- **MAC address:** fixed at build time (`MAC_ADDR`, default `02:00:00:00:00:01`).
  - Must be unique on your network -- give each board a different one.
- **IP address:** fixed at build time (`OUR_IP`, default `192.168.1.2`).
  - No DHCP -- pick a free address in your network's range.
  - Direct cable to a PC: set the PC's Ethernet adapter to a static IP in the same
    range (e.g. `192.168.1.1`).
- **UDP port:** one listening port (`LISTEN_PORT`, default `5000`).
- **Link:** 100 Mbit/s full-duplex only (normal for any modern switch/PC).
  10 Mbit/s and half-duplex do not work.

### What it can do

- **Ethernet**
  - Sends and receives frames through the RMII interface to the onboard PHY.
  - Adds preamble, CRC and padding on TX.
  - Checks CRC on RX -- bad frames are dropped.
  - Accepts only frames sent to our MAC or to broadcast.
  - 2 KB receive buffer -- a frame is passed on only after it fully arrives and is good.
- **ARP** -- answers "who has our IP?", so a PC finds the board with no setup.
- **Ping (ICMP)** -- answers ping requests, including large pings.
- **UDP receive**
  - Gives the payload to your logic byte by byte (`data_out`, with valid/ready).
  - Your logic can pause it (backpressure) by holding `ready_out` low.
  - Tells you who sent it (`peer_mac` / `peer_ip` / `peer_port`).
- **UDP send**
  - Your logic gives raw bytes (`data_in`) plus where to send them
    (`dst_mac_in` / `dst_ip_in` / `dst_port_in`).
  - The core builds the IP/UDP headers and checksum by itself.
  - Long data is split into several packets automatically (`MAX_CHUNK` bytes each,
    default 1024).
- **TX sharing** -- ARP replies, your UDP data and ping replies share the line
  (priority: ARP > UDP > ping).

### What it can't do

- **No TCP** -- UDP only (so no web server, SSH, etc.).
- **No DHCP and no DNS** -- IP is fixed, no name lookup.
- **Can't start a conversation by itself** -- it has no ARP table, so it can only
  send to a MAC your logic gives it. In practice: it replies to whoever talked to it.
- **No internet / other networks** -- no router (gateway) support.
- **No IP fragmentation** -- one UDP packet must fit in one frame (about 1472 bytes
  of data). Packets sent to it must not be bigger than that.
- **No reliability** -- UDP can lose packets and nothing resends them. Split chunks
  have no numbering. If you need this, add it in your own protocol (e.g. a small
  header with chunk number, and ACK/retry on the PC side).
- **Receive checks are basic:**
  - IP and UDP checksums of incoming packets are not checked (only the Ethernet CRC).
  - The destination IP of incoming UDP is not checked -- a broadcast UDP packet to
    our port is accepted too.
  - IP options, VLAN tags and IPv6 are not supported (ignored).
  - What *is* checked: a UDP packet whose length doesn't fit in its IP packet is
    dropped; a frame that ends before the UDP length says just ends the message
    early (your logic gets `last_out` on the last byte that arrived).
- **Outgoing UDP checksum is 0** ("not used" -- allowed in IPv4).
- **One port, one data stream** -- one `data_in` / `data_out` pair.
- **Busy ping is dropped** -- a ping that arrives while the last ping reply is still
  sending is ignored (the PC just retries).
- **No multicast, no PHY control (MDIO), no link status or statistics** -- only the
  debug signals `frame_dropped`, `mac_reject`, `app_busy`, `icmp_busy`.
- **Small RX buffer (2 KB)** -- if your logic pauses `ready_out` for a long time while
  the PC keeps sending, new frames are dropped. Pace the PC (e.g. wait for an ACK).

## Performance

- Link: RMII, 100 Mbit/s (2 bits every 50 MHz clock = 1 byte every 4 clocks, both RX and TX).
- Every frame has fixed overhead on top of its data: 8 bytes preamble/SFD + 4 bytes
  FCS + 96 bit-times idle gap after it (~12 bytes). A minimum-size frame is 60 bytes
  of data -- shorter data gets padded up to that, so small replies (ARP, short pings)
  cost close to the same wire time as a 60-byte one.
- `app_udp_tx` captures a whole chunk (up to `MAX_CHUNK` bytes, default 1024) from
  `data_in` *before* it starts sending it, and only accepts the next chunk after the
  current one has finished transmitting -- capture and send are not pipelined. For a
  steady stream of full-size chunks this costs roughly 20% of the throughput versus
  the raw 100 Mbit/s line rate (capture time adds on top of send time instead of
  overlapping with it). Worth revisiting (double-buffering) if real throughput over
  many chunks matters.
- Timing is met with a big margin: the whole design runs on one 50 MHz clock and
  has 6.2 ns of slack on a 20 ns period (see [Implementation Results](#implementation-results)).

## Flow

**Receiving data:** `net_stack` puts the incoming UDP data on `data_out` (byte by
byte, with `valid_out`/`last_out`/`ready_out`). At the same time it shows who sent
it on `peer_mac` / `peer_ip` / `peer_port`.

These three change as soon as the next request comes in -- so the application must
save them right away, while it still has the current request's data.

**Sending data back:** to reply, the application streams its data on `data_in`
(with `valid_in`/`last_in`/`ready_in`), and also drives `dst_mac_in` / `dst_ip_in`
/ `dst_port_in` with the mac/ip/port it saved earlier -- the request's "src" becomes
the reply's "dst". That's it: just the data plus those 3 saved values. `net_stack`
builds the rest of the UDP packet by itself (headers, checksum, splitting into
multiple packets if the data is too big for one).

## Tests

Two testbenches:

- `verification/tb_Chip_Top.sv` -- full chip, driven only through the RMII pins (like
  real hardware). Includes the PLL, PHY reset and the loopback in `Chip_Top.sv`.
  ![alt text](documentation/Test_2.png)
- `verification/tb_net_stack_tasks.sv` -- `net_stack` only, can drive `data_in` /
  `data_out` directly.

**`tb_Chip_Top`** (main regression -- all passing)

| Status | Test | Covers |
|--------|------|--------|
| ✅ | T1 ARP request | FPGA replies correctly to "who-has our IP" |
| ✅ | T2 Ping | ICMP echo request/reply, 32-byte payload |
| ✅ | T3 UDP loopback, one packet | UDP in -> `data_out` -> `data_in` -> UDP reply to the sender |
| ✅ | T4 UDP loopback, burst | 5 packets x 64 bytes back-to-back, every reply checked |
| ✅ | T5 Ping edge cases | Empty, short (padded), odd length, 1000 bytes, max size (1514-byte frame) |
| ✅ | T6 Short UDP | 1- and 3-byte payloads (padded frames both ways) |
| ✅ | T7 UDP multi-chunk | 1023 / 1024 / 1025 / 1472 bytes -- split at `MAX_CHUNK` |
| ✅ | T8 Silence | Ignored correctly: ARP / ping for another IP, wrong UDP port, other MAC, bad CRC, unknown EtherType, IP options (+ `frame_dropped` / `mac_reject` pulses checked) |
| ✅ | T9 Concurrent | ARP + ping + UDP back-to-back -- all 3 replies intact |
| ✅ | T10 Two peers | Back-to-back UDP from 2 IP/port pairs -- each reply goes to its own sender |
| ✅ | T11 Oversized frame | Frame bigger than the 2 KB RX FIFO is dropped; next ping still works |
| ✅ | T12 Truncated UDP | UDP length > IP length -> dropped; frame shorter than headers say -> message ends early (no hang); next packet clean |

**`tb_net_stack_tasks`** (`net_stack` only, drives `data_in` directly)

| Status | Test | Covers |
|--------|------|--------|
| ⚠️ | EX3 App stream out | UDP payload comes out on `data_out` correctly -- passed, re-run after the `udp_rx` fix |
| ❌ | EX7 App stream in, multi-chunk | Last run failed (payload off by one byte). Chunking itself passes in T7, so most likely a TB issue (older flat-buffer monitor / how it drives `data_in`) -- not yet investigated |
| ⚠️ | EX1, EX2, EX4, EX5, EX6 | Passed before, now commented out (all covered by `tb_Chip_Top` now) |

**Not tested yet**

| Status | Test | Covers |
|--------|------|--------|
| ❌ | Big transfer (256x256 image) | 193 x 1020-byte packets -- call is ready in `tb_Chip_Top`, commented out (slow) |
| ❌ | Real board | Bitstream builds and meets timing; not yet checked on the board with a PC |

✅ passing  ⚠️ needs re-run  ❌ failing / not tested


## Implementation Results

`Chip_Top` (full chip, including the loopback stub), after place & route.
Vivado 2025.1, part `xc7a100tcsg324-1` (Nexys A7-100T).

### Resources

| Resource        | Used | Available | Util% |
|-----------------|------|-----------|-------|
| Slice LUTs      |  887 |     63400 |  1.40 |
| Flip-flops      | 1015 |    126800 |  0.80 |
| Block RAM (RAMB18) | 3 |       270 |  1.11 |
| DSP             |    0 |       240 |  0.00 |

The 3 block RAMs are: the RX frame FIFO (2 KB), the ping reply buffer (2 KB) and the
UDP TX chunk buffer (`MAX_CHUNK` = 1 KB).

### Timing

| Clock | Period | Worst setup slack (WNS) | Worst hold slack (WHS) |
|-------|--------|-------------------------|------------------------|
| `clk_out1_clk_wiz_0` (50 MHz RMII clock) | 20 ns | +6.242 ns | +0.057 ns |

- All timing constraints met, no failing paths.
- The 100 MHz board clock only feeds the PLL; all logic runs on the 50 MHz clock.

## Modules

**Top level**

- `Chip_Top` -- board top: PLL (100 -> 50 MHz), PHY reset, 50 MHz clock out to the
  PHY, `net_stack`, and the loopback stub (to be replaced by real processing logic).
- `net_stack` -- the whole network stack; this is what an application connects to.

**RX path** (`design/rx_ethernet/`)

```
rmii_rx -> eth_frame_rx -> mac_filter -> eth_packet_fifo -> udp_rx / arp_responder / icmp_responder
```

- `rmii_rx` -- turns the 2-bit RMII signals into bytes.
- `eth_frame_rx` -- finds the start of the frame, checks the CRC.
- `mac_filter` -- keeps only frames for our MAC or broadcast.
- `eth_packet_fifo` -- 2 KB buffer; a frame is released only once it's complete and good.
- `udp_rx` -- reads UDP packets for our port and streams the payload to the application.
- `rx_ethernet` -- wrapper for the RX blocks above (up to the FIFO).

All three parsers (`udp_rx`, `arp_responder`, `icmp_responder`) read the same FIFO
output at the same time; each one ignores frames that aren't its type.

**Protocol blocks** (`design/net_stack/`)

- `arp_responder` -- answers "who has our IP?".
- `icmp_responder` -- answers ping.
- `app_udp_tx` -- takes the application's bytes + destination, builds UDP packets,
  splits long data into chunks.
- `tx_mux3` -- lets one sender use the TX line at a time (ARP > UDP > ping).

**TX path** (`design/tx_ethernet/`)

```
tx_mux3 -> eth_frame_tx -> rmii_tx
```

- `eth_frame_tx` -- adds preamble, Ethernet header, padding and CRC.
- `rmii_tx` -- sends bytes out as 2-bit RMII signals.
- `tx_ethernet` -- wrapper for the two TX blocks above.

**Not used** (old versions, kept in the repo): `tx_mux2.sv`, `udp_echo.sv`.
