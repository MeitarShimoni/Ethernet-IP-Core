#!/usr/bin/env python3
"""
test_1.py -- end-to-end network test against the FPGA's net_stack.

IMPORTANT, read before running:
  1. Chip_Top (the actual hardware top-level: clocking + PHY reset sequencer)
     does not exist yet -- net_stack cannot be programmed onto a board today.
  2. Even once it does, net_stack's data_in/data_out application ports go
     nowhere right now -- there's no application logic wired up to echo or
     process anything, so step 3 below (the image round-trip) WILL NOT GET
     A REPLY until some FPGA-side logic drives data_in back. Steps 1 and 2
     (ARP + ping) don't depend on that and should work the moment hardware
     exists, since arp_responder/icmp_responder are self-contained.
  3. FPGA_IP below MUST be inside your actual router's LAN subnet and not
     already used by another device -- there is no DHCP client in this
     design, OUR_IP is a compile-time parameter.

What this script does:
  Step 1 -- ping FPGA_IP (also resolves ARP as a side effect of the OS
            sending the ICMP packet; there's no clean way to separate "do
            ARP" from "do ping" without raw sockets/scapy, so this script
            doesn't try to).
  Step 2 -- read the OS's ARP cache for FPGA_IP and print the MAC that step
            1 resolved, as a visibility check (this is the FPGA's answer to
            arp_responder's "who-has", not something the script needs to
            use directly -- regular UDP sockets don't need the MAC, the OS
            resolves it transparently for every packet).
  Step 3 -- resize a test image to 256x256, split it into UDP datagrams
            (net_stack does not support IP fragmentation, so this script
            fragments the image itself, same idea app_udp_tx uses for
            replies: MAX_CHUNK-sized pieces), send them all, and listen for
            a reply in parallel on the same socket. Whatever comes back is
            reassembled and saved next to this script.

Chunk framing (this script's own tiny protocol -- net_stack doesn't give
you one, so this is what a future FPGA-side application would need to
mirror if it's meant to echo images back in order):
    each UDP payload = 2-byte seq (big-endian) + 2-byte total-chunk-count
                        (big-endian) + raw image chunk bytes

Usage:
    pip install pillow
    python test_1.py --ip 192.168.1.2 --port 5000 [--image path/to/pic.jpg]
"""

import argparse
import socket
import struct
import subprocess
import sys
import threading
import time
from math import ceil
from typing import Dict, List, Optional

try:
    from PIL import Image
except ImportError:
    print("This script needs Pillow: pip install pillow")
    sys.exit(1)

IMAGE_SIZE   = (256, 256)
HEADER       = struct.Struct(">HH")     # seq, total_chunks
CHUNK_BYTES  = 1020                     # + 4-byte header = 1024 bytes/packet,
                                         # matching net_stack's MAX_CHUNK default
RECV_TIMEOUT_S = 5.0                    # how long to wait for the reply to finish


# -----------------------------------------------------------------------
# Step 1: ping (also triggers ARP resolution as an OS-level side effect)
# -----------------------------------------------------------------------
def check_ping(ip: str) -> bool:
    print(f"[1/3] ping {ip} ...")
    is_windows = sys.platform.startswith("win")
    cmd = ["ping", "-n", "4", ip] if is_windows else ["ping", "-c", "4", ip]
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
    except Exception as e:
        print(f"      could not run ping: {e}")
        return False
    ok = result.returncode == 0
    print(result.stdout.strip())
    print("      PASS -- device answered ICMP echo" if ok else "      FAIL -- no ICMP reply")
    return ok


# -----------------------------------------------------------------------
# Step 2: read back what the OS learned from ARP
# -----------------------------------------------------------------------
def get_arp_mac(ip: str) -> Optional[str]:
    print(f"[2/3] reading ARP cache for {ip} ...")
    is_windows = sys.platform.startswith("win")
    cmd = ["arp", "-a", ip] if is_windows else ["ip", "neigh", "show", ip]
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
    except Exception as e:
        print(f"      could not run arp: {e}")
        return None
    for line in result.stdout.splitlines():
        if ip in line:
            for token in line.replace("-", ":").split():
                if token.count(":") == 5:
                    print(f"      PASS -- {ip} is at {token}")
                    return token
    print("      FAIL -- no ARP entry found (ping may not have reached the device)")
    return None


# -----------------------------------------------------------------------
# Step 3: resize + chunk-send an image, receive the reply in parallel
# -----------------------------------------------------------------------
def make_test_image(path: Optional[str]) -> bytes:
    if path:
        img = Image.open(path).convert("RGB")
    else:
        print("      no --image given, generating a synthetic test pattern")
        img = Image.new("RGB", IMAGE_SIZE)
        px = img.load()
        for y in range(IMAGE_SIZE[1]):
            for x in range(IMAGE_SIZE[0]):
                px[x, y] = (x % 256, y % 256, (x + y) % 256)
    img = img.resize(IMAGE_SIZE)
    return img.tobytes()  # raw RGB, 256*256*3 = 196608 bytes


def split_into_chunks(data: bytes) -> List[bytes]:
    total = ceil(len(data) / CHUNK_BYTES)
    packets = []
    for seq in range(total):
        piece = data[seq * CHUNK_BYTES : (seq + 1) * CHUNK_BYTES]
        packets.append(HEADER.pack(seq, total) + piece)
    return packets


def sender(sock: socket.socket, dest, packets: List[bytes]):
    for pkt in packets:
        sock.sendto(pkt, dest)
    print(f"      sent {len(packets)} packets ({sum(len(p) for p in packets)} bytes incl. headers)")


def receiver(sock: socket.socket, result: Dict, stop_after_idle_s: float):
    chunks = {}
    total_expected = None
    last_rx = time.time()
    while True:
        sock.settimeout(0.5)
        try:
            data, _addr = sock.recvfrom(2048)
        except socket.timeout:
            if chunks and (time.time() - last_rx) > stop_after_idle_s:
                break
            if not chunks and (time.time() - last_rx) > stop_after_idle_s * 2:
                break
            continue
        last_rx = time.time()
        seq, total = HEADER.unpack(data[:4])
        chunks[seq] = data[4:]
        total_expected = total
        if len(chunks) == total_expected:
            break
    result["chunks"] = chunks
    result["total_expected"] = total_expected


def run_image_test(ip: str, port: int, image_path: Optional[str], out_path: str):
    print(f"[3/3] image round-trip to {ip}:{port} ...")
    data = make_test_image(image_path)
    packets = split_into_chunks(data)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("", 0))  # ephemeral local port; the reply comes back to this

    result = {}
    rx_thread = threading.Thread(target=receiver, args=(sock, result, RECV_TIMEOUT_S))
    rx_thread.start()                      # start listening before we send
    sender(sock, (ip, port), packets)
    rx_thread.join()

    chunks = result.get("chunks", {})
    total_expected = result.get("total_expected")

    if not chunks:
        print("      FAIL -- no reply received at all.")
        print("      Expected right now: net_stack has nothing wired to data_in,")
        print("      so there is no application to send a reply back yet.")
        sock.close()
        return False

    if total_expected is None or len(chunks) != total_expected:
        print(f"      PARTIAL -- got {len(chunks)}/{total_expected or '?'} chunks")

    ordered = b"".join(chunks.get(i, b"\x00" * CHUNK_BYTES) for i in range(total_expected or len(chunks)))
    try:
        img = Image.frombytes("RGB", IMAGE_SIZE, ordered[: IMAGE_SIZE[0] * IMAGE_SIZE[1] * 3])
        img.save(out_path)
        print(f"      saved reassembled image to {out_path}")
    except Exception as e:
        print(f"      could not rebuild image from reply: {e}")

    matched = ordered[: len(data)] == data
    print("      PASS -- reply matches what was sent (pure echo)" if matched
          else "      reply received but does not byte-match the original "
               "(expected unless the FPGA app is a real echo)")
    sock.close()
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                  formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", default="192.168.1.2", help="FPGA's OUR_IP")
    ap.add_argument("--port", type=int, default=5000, help="FPGA's LISTEN_PORT")
    ap.add_argument("--image", default=None, help="image to resize+send; omit for a synthetic test pattern")
    ap.add_argument("--out", default="received_test1.png", help="where to save whatever comes back")
    ap.add_argument("--skip-checks", action="store_true", help="skip ping/ARP, go straight to the image test")
    args = ap.parse_args()

    if not args.skip_checks:
        if not check_ping(args.ip):
            print("\nStopping -- device did not answer ping. Fix connectivity/IP config first.")
            sys.exit(1)
        get_arp_mac(args.ip)  # informational only, not required to proceed
    else:
        print("[1/3][2/3] skipped (--skip-checks)")

    run_image_test(args.ip, args.port, args.image, args.out)


if __name__ == "__main__":
    main()
