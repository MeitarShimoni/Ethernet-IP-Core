# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

A from-scratch Ethernet MAC + ARP + ICMP + UDP stack in SystemVerilog, targeting a Nexys A7-100T
board (onboard 10/100 PHY, RMII interface, 50 MHz RMII clock derived from the board's 100 MHz
oscillator). No vendor MAC/IP core is used anywhere — every layer (RMII framing, CRC32, MAC
filtering, ARP, ICMP echo, UDP RX/TX, TX arbitration) is hand-written RTL in `design/`.

There is no software build system (no Makefile/npm/etc.) — this is a Vivado project. All
"building" and "testing" happens through Vivado's simulator (xsim) or synthesis/implementation.

## Commands

**There is no CLI test runner.** Simulations are run from Vivado (GUI or Tcl console):

- Two separate `.xpr` projects exist under `vivado_project/`, each scoped to a different level
  of the design — open the one that matches what you're changing:
  - `vivado_project/Ethernet_V2/Ethernet_V2.xpr` — top = `net_stack`, sim top =
    `tb_net_stack_tasks`. Use this for anything below `Chip_Top` (ARP/ICMP/UDP protocol logic,
    the `data_in`/`data_out` app interface, `app_udp_tx`, the arbiter).
  - `vivado_project/Chip_Top_Ethernet/Chip_Top_Ethernet.xpr` — top = `Chip_Top`, sim top =
    `tb_Chip_Top`. Use this for anything involving clocking/reset/PHY sequencing or the
    full-chip loopback; the `clk_wiz_0` Clocking Wizard IP (100 MHz → 50 MHz) is already
    generated in this project.
- Typical Tcl console flow once a project is open: `relaunch_sim` then `run all` (or `run -all`).
  Both testbenches `$display`/`$error` their way through named tests and print `ALL TESTS PASSED`
  or `N ERROR(S)` at the end — grep the transcript for `Error:` rather than relying on return
  codes.
- Synthesis/implementation of `Chip_Top` uses `design/ethenet_constraint.xdc`, already wired
  into `Chip_Top_Ethernet.xpr` (referenced in place, not copied). It must **not** contain a
  `create_clock` on `clk`: `clk_wiz_0`'s own XDC already defines that clock, and a second
  definition (`create_clock -add ...`) makes Vivado create two generated clocks on the PLL output
  → TIMING-6 / TIMING-56 critical warnings. Current state: timing met (WNS ≈ +6.2 ns at 50 MHz),
  remaining methodology warnings are only LUTAR-1 and SYNTH-6 (see "Next steps").
- **Vivado does not always notice edits to sources outside the project folder** (all RTL lives in
  `../../design/`). "Generate Bitstream" can then silently re-write the bitstream from the *old*
  routed checkpoint. After editing RTL, force a full rebuild:
  `reset_run synth_1; launch_runs impl_1 -to_step write_bitstream -jobs 4; wait_on_run impl_1`
  — then check that `synth_1/Chip_Top.dcp` and `impl_1/Chip_Top.bit` are newer than the edit.
- Reports to read after a run: `vivado_project/Chip_Top_Ethernet/Chip_Top_Ethernet.runs/impl_1/`
  `Chip_Top_timing_summary_routed.rpt`, `Chip_Top_utilization_placed.rpt`,
  `Chip_Top_methodology_drc_routed.rpt`. Sim transcripts land in
  `<project>.sim/sim_1/behav/xsim/simulate.log`.

## Architecture

### RX chain (shared by every protocol parser)

```
RMII pins -> rmii_rx -> eth_frame_rx -> mac_filter -> eth_packet_fifo -> (one shared byte stream)
```

`eth_packet_fifo` is a commit/rewind FIFO: a frame's bytes are written speculatively as they
arrive and only become visible on the read side (`rd_data`/`rd_valid`/`rd_last`, FWFT) once
`frame_done && frame_ok` commits it — a bad-CRC or wrong-MAC frame just rewinds the write
pointer. **Every one of `udp_rx`, `arp_responder`, `icmp_responder` taps this exact same
`rd_data`/`rd_valid`/`rd_last`/`rd_ready` bus simultaneously.** `rd_ready` is owned by `udp_rx`
alone; the other two are passive observers that just key off the same `cnt`/`rd_last` and bail
on frames that aren't theirs — there is no explicit dispatcher. If you add a fourth parser, it
follows the same tap-and-bail pattern, not a new mux stage on the RX side.

### TX arbiter

Three producers (`arp_responder`, `app_udp_tx`, `icmp_responder`) feed `tx_mux3`, a priority
arbiter (ARP > app UDP > ICMP) that grants one port at a time until its `pl_last`, then hands the
winner's `dst_mac`/`ether_type`/payload stream to `tx_ethernet` (`eth_frame_tx` + `rmii_tx`),
which adds preamble/SFD/padding-to-60/FCS/IFG. `tx_mux2.sv` and `udp_echo.sv` are **dead code**
— an earlier two-port version and the auto-echo responder, both superseded by `tx_mux3` +
`app_udp_tx` but left in the repo rather than deleted.

### The application interface (`net_stack`'s `data_in`/`data_out`)

This is the one contract most bugs in this codebase have come from, so read it carefully before
touching anything that produces a reply:

- **Receiving:** `net_stack` streams decoded UDP payload out on `data_out`/`valid_out`/`last_out`
  (real valid/ready — `ready_out` backpressures the *entire* shared RX tap via `udp_rx`, which
  stalls `rd_ready` during its `PAYLOAD` state only). Alongside it, `peer_mac`/`peer_ip`/
  `peer_port` identify the sender — but these are **live** and get overwritten the moment the
  next inbound packet's header is parsed. Any consumer that needs to reply later must copy them
  out immediately, not hold a reference.
- **Sending:** a reply is built by streaming raw bytes into `data_in`/`valid_in`/`last_in` plus
  an **explicit** destination on `dst_mac_in`/`dst_ip_in`/`dst_port_in` (sampled by `app_udp_tx`
  on the first byte of each message, held for the whole message). `app_udp_tx` does not read
  `peer_mac` itself — that was an earlier design (implicit live-peer addressing) that was
  deliberately replaced because it breaks the moment there's real processing latency between
  receiving a request and starting the reply.
- `net_stack` does not support IP fragmentation and has no DHCP client — `OUR_IP`/`MAC_ADDR` are
  compile-time parameters, and any payload that doesn't fit in one UDP datagram must be chunked
  by the sender (`app_udp_tx` does this automatically on the TX side, splitting at `MAX_CHUNK`
  bytes per datagram; nothing reassembles fragments on the RX side).
- `Chip_Top.sv` currently just loops `data_out` straight back into `data_in` (with
  `dst_mac_in <= peer_mac` etc.) as a stand-in for a real application — it exists to exercise
  `app_udp_tx` and the arbiter on real hardware before any actual processing logic is written.
  A real application replaces that loopback block only; the clocking/reset/`net_stack`
  instantiation above it stays the same.

### Checksums: never walk the payload

- `icmp_responder` reuses the *request's* ICMP checksum and patches it incrementally (RFC 1624:
  `HC' = ~(~HC + ~m + m')` for the one 16-bit word that changes, Type 8 → 0) rather than
  re-summing the variable-length message. Any change to which fields a reply flips relative to
  its request needs the patch formula updated accordingly, not just "add up the new bytes."
- The **IP header** checksum (in both `icmp_responder` and `app_udp_tx`) is computed fresh, but
  only from header fields (constants + length + the two IPs) — never from the payload.
- `app_udp_tx` sends **UDP checksum = 0** ("not used", legal in IPv4), so it never needs to walk
  the payload either.
- Nothing on the RX side verifies IP or UDP checksums — the Ethernet CRC is the only integrity
  check.

### Testbenches

`verification/tb_Chip_Top.sv` is the **main regression** (12 tests, all passing as of
2026-12-14): ARP, ping (incl. empty / odd / 1000 B / max 1472 B), UDP loopback single + burst,
short padded UDP, multi-chunk at the `MAX_CHUNK` edges (1023/1024/1025/1472), silence cases
(foreign IP/MAC, wrong port, bad CRC, unknown EtherType, IP options), concurrent ARP+ping+UDP,
two peers, oversized frame (> RX FIFO), truncated UDP length. It drives only the RMII pins.
A `state` enum labels the running test in the waveform — add a name when adding a test.

Helpers to reuse for new tests (don't re-implement):
- `udp_loopback_check(len, name[, src_ip, src_port])` — sends one UDP packet, expects the
  loopback reply split into `MAX_CHUNK` chunks, each checked byte-exact.
- `ping_check(len, name)`, `expect_frame`, `expect_no_frame` (consumes any unexpected frame so
  later checks stay aligned), `expect_frames_any_order` (for replies whose order the arbiter
  decides), `expect_dropped` + `drop_cnt`/`reject_cnt` (counts `frame_dropped`/`mac_reject`).
- `send_frame(f, 1)` sends with a corrupted FCS; `build_udp_frame_ipopts` builds an IHL=6 packet.
- `make_pattern(q, len)` — payload whose bytes 0 and 256/1024 differ, so a repeated or shifted
  chunk can't pass by accident.
- Mismatch printing is capped at 8 bytes per frame to keep transcripts short.
- `MAX_CHUNK` is a localparam in the TB and must match `Chip_Top`'s.

**Known-fragile pattern:** `tb_Chip_Top.sv`'s frame monitor tracks each completed frame's
boundary explicitly (`frame_end_idx`, a queue of byte offsets) rather than a flat shared buffer +
counter, because a burst of several replies can complete in the background while the testbench is
still busy *sending* the next request, before any checking code has run once. A flat-buffer
monitor silently concatenates whatever arrived in the meantime and misattributes it to the first
check. `tb_net_stack_tasks.sv` still uses the older flat-buffer pattern — its multi-chunk example
**EX7 currently fails** (1025 errors, every payload byte off by one). Since `tb_Chip_Top` T7
passes the same chunk-boundary cases, this is most likely a TB problem (monitor or how EX7 drives
`data_in`), but it hasn't been investigated. Any new burst/streaming test should follow
`tb_Chip_Top.sv`'s offset-tracking approach, not copy the older one.

### Miscellaneous gotchas

- `design/rx_ethernet/udp_rx .sv` has a literal space before `.sv` in its filename.
- `udp_rx` length handling: it latches the IP Total Length and drops (DRAIN, no payload out) any
  packet whose `UDP length + 20 > IP total length`. If the headers agree but the frame still ends
  early, `pay_last` is forced on the last byte that arrived (`|| rd_last`) — without that, the
  consumer waited forever for `last` and the truncated bytes got glued onto the next message
  (found by `tb_Chip_Top` T12). `udp_rx` does **not** check the destination IP (bytes 30–33), so a
  broadcast UDP to `LISTEN_PORT` is accepted.
- `rmii_rx` assumes 100 Mbit/s (one dibit per 50 MHz clock); there is no MDIO, so the PHY runs on
  its power-up auto-negotiation. 10 Mbit/s or half-duplex links won't work.
- `udp_rx`'s `pay_valid` is a real held valid/ready signal (not a one-cycle pulse) — a consumer
  must hold its data stable and only deassert once `pay_ready` is seen asserted alongside it, the
  same FWFT idiom used throughout this codebase (`eth_packet_fifo`'s read side, `app_udp_tx`'s
  RAM read pipeline, etc.).
- Counters like `wcnt`/`idx_tx`/`raddr` across `udp_echo`/`icmp_responder`/`app_udp_tx` all use
  the same "RAM read is one cycle behind the write/index" pipeline — when adding a new
  buffer-then-stream module, the read-address increment has to start one cycle *before* the
  buffered region begins (`idx >= boundary - 1`, not `idx >= boundary`), or the first buffered
  byte gets duplicated and the last one silently dropped — this exact off-by-one has bitten both
  `udp_echo.sv` and an early draft of `icmp_responder.sv`.

## Version control

- Git repo, branch `main`, versions as tags (`v2.0` = first commit: sim passing, timing met, not
  yet board-tested). Remote `origin`: private GitHub repo
  https://github.com/MeitarShimoni/Ethernet-IP-Core (push tags with `--follow-tags`).
- Commit after each verified change (sim passing / rebuild done), not mid-debug.
- `.gitignore` keeps only sources: Vivado build folders (`.runs`, `.cache`, `.sim`, `.gen`, ...),
  bitstreams (publish `.bit` as a GitHub Release instead), logs and `.claude/settings.local.json`
  are excluded. The IP is kept as `clk_wiz_0.xci`; Vivado regenerates its output products.
- `design/FPGA-Ethernet-RX-UDP-Streamer-Project-Nexys-A7-/` is the git history of the older
  project's separate GitHub repo — ignored here, never add it to this repo.

## Status and next steps (as of 2026-12-14)

**Done:** `tb_Chip_Top` 12/12 passing; `Chip_Top` synthesized + implemented with the `udp_rx`
fix (887 LUTs, 1015 FFs, 3 RAMB18, WNS +6.242 ns, WHS +0.057 ns); bitstream
`impl_1/Chip_Top.bit` built 2026-12-14 14:28. README has the spec, tests and implementation tables.
**Not yet tested on the real board.**

**Next session — on the board (in order):**
1. Program `Chip_Top.bit`. Connect the board to the PC with a cable (or through a switch).
2. PC Ethernet adapter: static IP `192.168.1.1`, mask `255.255.255.0`. Allow UDP in Windows
   Firewall for the Python script (most common "works in sim, not on board" cause).
3. `ping 192.168.1.2` → must reply. `arp -a` → must show `02-00-00-00-00-01`. If ping fails but
   ARP works, look at ICMP; if ARP fails too, look at link/PHY (link LED, `eth_rstn`, 100 Mbit
   full-duplex, `eth_refclk`).
4. Small UDP echo first (one short packet to port 5000, same bytes must come back), then
   `scripts/test_1.py` for the 256x256 image.
   - ⚠ `test_1.py` sends all 193 packets back-to-back at full speed. The loopback can't keep up
     at line rate (per 1 KB chunk it spends ~1 K clocks capturing + ~4.3 K clocks sending, while
     a new 1 KB frame arrives every ~4.4 K clocks), and the RX FIFO only holds ~2 frames, so
     packets **will be dropped**. Add pacing (a small delay or a send window) before blaming RTL.
   - `test_1.py` and `scripts/ScriptsReadme.md` still say "Chip_Top doesn't exist / nothing wired
     to data_in" — stale, needs updating.

**Open RTL / TB items (no board needed):**
- `udp_rx`: add the destination-IP check (bytes 30–33 vs `OUR_IP`, same as `icmp_responder`).
- `Chip_Top`: add a reset synchronizer for `sys_rst_n = locked & rst_n` (fixes LUTAR-1;
  async assert, sync deassert on `clk50`).
- `tb_net_stack_tasks` EX7 failure (see Testbenches) — investigate; re-run the whole TB since
  `udp_rx` changed.
- Optional: 256x256 sim run (`send_n_udp_payloads(..., 193, 1020, "IMG256")`, commented out in
  `tb_Chip_Top`) — slow.
- Later: replace the loopback in `Chip_Top.sv` with the real processing logic, plus a small
  chunk/ACK protocol (sequence numbers + PC-side retry), since UDP has no reliability.
