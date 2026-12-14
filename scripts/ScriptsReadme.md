# Scripts

PC-side test scripts for exercising the FPGA over a real network (as opposed
to the SystemVerilog testbenches in `verification/`, which drive the RTL
directly in simulation).

## test_1.py -- image round-trip over UDP

**What it needs before it can actually pass:**
- `Chip_Top` built and programmed onto hardware (doesn't exist yet -- see
  `verification/tb_Chip_Top.sv` for the interface it needs to have).
- Something wired to `net_stack`'s `data_in`/`data_out` ports. Right now
  there is no FPGA-side application at all, so step 3 below will send the
  image and get silence back -- that's expected until an application (even
  a trivial loopback) exists on the FPGA side.
- `OUR_IP` (a `net_stack` parameter, no DHCP client exists) set to an address
  inside your actual router's LAN subnet, not already used by another
  device.

**What it does, and why it's ordered this way:**

| Step | What happens | What it actually proves |
|------|--------------|--------------------------|
| 1. Ping | OS sends an ICMP echo request to `OUR_IP` | `icmp_responder` answers pings. Also the step that makes ARP happen -- the OS resolves the MAC before it can send anything, automatically. |
| 2. Read ARP cache | Script reads the OS's own ARP table for `OUR_IP` | `arp_responder` answered "who-has" correctly -- shows the resolved MAC, purely for visibility (nothing later in the script needs it directly; the OS handles MAC resolution for every packet on its own). |
| 3. Image round-trip | Resize an image to 256x256, split it into UDP packets, send them all, listen for a reply at the same time (parallel send/receive on one socket) | The actual data path: `data_out` -> application -> `data_in`, once there's something on the FPGA side to drive it. |

There's no way to cleanly separate "do ARP" from "do ping" using plain
sockets (no raw-packet library like scapy here) -- a normal ping already
triggers ARP resolution as a side effect at the OS level, which is why
step 2 reads the result of step 1 instead of being a fully independent
step.

**Why the image gets fragmented manually (step 3):** `net_stack` does not
support IP fragmentation -- `udp_rx` only understands one complete,
unfragmented UDP datagram per frame. A 256x256 RGB image (196,608 bytes) is
far bigger than one Ethernet frame can carry, so the script splits it into
~1024-byte pieces and sends each as its own UDP packet, tagging each one
with a tiny 4-byte header (`seq`, `total_chunks`) it invented itself --
`net_stack` has no sequencing/reassembly of its own, same way `app_udp_tx`
only knows how to chunk outgoing data, not how to number it for
reassembly. Any future FPGA-side application that's meant to echo chunks
back in order would need to understand (or at least preserve) that same
2-field header.

**Usage:**
```
pip install pillow
python test_1.py --ip 192.168.1.2 --port 5000
python test_1.py --ip 192.168.1.2 --port 5000 --image my_photo.jpg
python test_1.py --ip 192.168.1.2 --port 5000 --skip-checks   # straight to step 3
```
