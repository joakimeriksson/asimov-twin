"""UNFINISHED, not wired into v1node yet: the head's web app is reached over its Wi-Fi instead (sbc-emu's
Pi 5 `--wifi ... --wifi-fwd`). Kept as the start of a wired route.

Asimov's Ethernet through the world node: a switch between the motion board and the head, and on
it a small gateway that lets the host reach the head's TCP ports (the live page's link to Menlo's
asimov-manager, port 80 on the head).

Without it, a topology wires `mcb.eth0` to `head.eth0`. With it (`python -m bridge.v1node
--eth-gateway HOST:PORT-:GUESTPORT`), both go to the world instead: `[mcb.eth0, world.eth_mcb]`
and `[head.eth0, world.eth_head]`. Every frame that comes in on one port goes out of the other in
the same step: the switch adds at most one round of the kernel to a frame's way. Frames for the
gateway's own address stop here, and the gateway's own frames go to the head.

The gateway is a host on the head's subnet (GATEWAY_IP, a MAC of its own) with just enough TCP to
be a client: each connection to HOST:PORT on the host opens a connection from the gateway to the
head's GUESTPORT, and the bytes go both ways. It answers ARP for its address and learns the head's
MAC from the head's own frames. The wire is lossless and keeps order, so nothing is reordered here;
a segment that no ACK covers within RTO_NS of virtual time is sent again (go-back-N) all the same.
Options: the MSS in the SYN, nothing else (no window scaling, no SACK, no timestamps).

What the host sends enters the run at whatever virtual time the world has when it arrives, so a run
with a gateway does not repeat (the live world says so to the kernel).
"""
from __future__ import annotations

import random
import socket
import struct
import threading
from collections import deque
from dataclasses import dataclass, field

GATEWAY_IP = "10.0.0.3"
HEAD_IP = "10.0.0.2"
GATEWAY_MAC = bytes.fromhex("02a51e000003")      # locally administered
BROADCAST = b"\xff" * 6
ETH_ARP, ETH_IP = 0x0806, 0x0800
FIN, SYN, RST, PSH, ACK = 0x01, 0x02, 0x04, 0x08, 0x10
MSS = 1400
WINDOW = 65535
RTO_NS = 500_000_000
MASK = 0xFFFFFFFF
PORTS = ("eth_mcb", "eth_head")


def csum(b: bytes) -> int:
    """The Internet checksum (RFC 1071)."""
    if len(b) % 2:
        b += b"\0"
    s = sum(struct.unpack(f"!{len(b) // 2}H", b))
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return ~s & 0xFFFF


def pad(frame: bytes) -> bytes:
    return frame + b"\0" * max(0, 60 - len(frame))


@dataclass
class Conn:
    """One host connection and its TCP connection to the head."""
    sock: socket.socket
    sport: int
    state: str = "new"              # new, syn_sent, open, closed
    iss: int = 0
    snd_una: int = 0
    rcv_nxt: int = 0
    peer_win: int = 0
    buf: bytearray = field(default_factory=bytearray)   # host bytes from snd_una on
    sent: int = 0                   # of buf, sent and not yet acknowledged
    fin_sent: bool = False
    fin_acked: bool = False
    peer_fin: bool = False
    host_eof: bool = False
    last_ack_t: int = 0
    syn_t: int = 0
    inbox: deque = field(default_factory=deque)          # from the host: bytes, or None at its end
    to_host: deque = field(default_factory=deque)        # to the host: bytes, or None at the head's end
    wake: threading.Event = field(default_factory=threading.Event)


class EthGateway:
    """The switch and the gateway. `step` takes a world step's Ethernet frames and returns its own."""

    def __init__(self, spec: str, gw_ip: str = GATEWAY_IP, head_ip: str = HEAD_IP, log=None):
        host, _, guest = spec.partition("-")
        if not guest.startswith(":") or ":" not in host:
            raise ValueError(f"--eth-gateway {spec}: expected HOST:PORT-:GUESTPORT")
        h, _, p = host.rpartition(":")
        self.guest_port = int(guest[1:])
        self.ip, self.head_ip = socket.inet_aton(gw_ip), socket.inet_aton(head_ip)
        self.mac, self.head_mac = GATEWAY_MAC, None
        self.log = log
        self.lock = threading.Lock()
        self.conns: dict[int, Conn] = {}
        self.next_port = 40000
        self.ip_id = 0
        self.arp_t = -1
        self.forwarded = {p: 0 for p in PORTS}
        self.pending: list[bytes] = []          # the gateway's own frames, for the next step's end
        self.connections = 0
        self.server = socket.create_server((h or "127.0.0.1", int(p)))
        self.addr = self.server.getsockname()
        threading.Thread(target=self._accept, daemon=True, name="ethgw-accept").start()

    # ------------------------------------------------------------------ the host's side
    def _accept(self) -> None:
        while True:
            sock, _ = self.server.accept()
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.lock:
                port = self.next_port
                self.next_port = 40000 + (self.next_port - 40000 + 1) % 20000
                c = self.conns[port] = Conn(sock, port)
                self.connections += 1
            threading.Thread(target=self._read, args=(c,), daemon=True).start()
            threading.Thread(target=self._write, args=(c,), daemon=True).start()

    @staticmethod
    def _read(c: Conn) -> None:
        try:
            while True:
                data = c.sock.recv(65536)
                if not data:
                    break
                c.inbox.append(data)
        except OSError:
            pass
        c.inbox.append(None)

    @staticmethod
    def _write(c: Conn) -> None:
        while True:
            c.wake.wait()
            c.wake.clear()
            while c.to_host:
                data = c.to_host.popleft()
                try:
                    if data is None:
                        c.sock.shutdown(socket.SHUT_WR)
                        return
                    c.sock.sendall(data)
                except OSError:
                    return

    # ------------------------------------------------------------------ the world's side
    def step(self, t_prev: int, t: int, frames: list[dict]) -> list[dict]:
        """The step's Ethernet frames in (kernel events on eth_mcb / eth_head); the frames out, at `t`."""
        out = []
        for e in frames:
            data = bytes.fromhex(e.get("data", ""))
            port = e["port"]
            if len(data) < 14:
                continue
            dst = data[:6]
            if port == "eth_head":
                self._learn(data)
            if dst != self.mac:                  # the switch
                other = PORTS[1] if port == PORTS[0] else PORTS[0]
                out.append(self._event(other, t, data))
                self.forwarded[other] += 1
            if port == "eth_head" and (dst == self.mac or dst == BROADCAST):
                self._receive(data, t)
        out += [self._event("eth_head", t, f) for f in self._send(t)]
        return out

    @staticmethod
    def _event(port: str, t: int, data: bytes) -> dict:
        return {"type": "frame", "t": t, "port": port, "kind": "eth", "data": data.hex()}

    def _learn(self, data: bytes) -> None:
        typ = struct.unpack_from("!H", data, 12)[0]
        if typ == ETH_IP and len(data) >= 34 and data[26:30] == self.head_ip:
            self.head_mac = data[6:12]
        elif typ == ETH_ARP and len(data) >= 42 and data[28:32] == self.head_ip:
            self.head_mac = data[22:28]

    def _receive(self, data: bytes, t: int) -> None:
        typ = struct.unpack_from("!H", data, 12)[0]
        if typ == ETH_ARP and len(data) >= 42:
            op, sha, spa, tpa = struct.unpack_from("!H", data, 20)[0], data[22:28], data[28:32], data[38:42]
            if op == 1 and tpa == self.ip:
                self.pending.append(pad(sha + self.mac + struct.pack("!H", ETH_ARP)
                                        + struct.pack("!HHBBH6s4s6s4s", 1, ETH_IP, 6, 4, 2, self.mac, self.ip, sha, spa)))
            return
        if typ != ETH_IP or len(data) < 34:
            return
        ip = data[14:]
        ihl, total, proto = (ip[0] & 15) * 4, struct.unpack_from("!H", ip, 2)[0], ip[9]
        if proto != 6 or ip[16:20] != self.ip or ip[12:16] != self.head_ip:
            return
        tcp = ip[ihl:total]
        sport, dport, seq, ack, off, flags, win = struct.unpack_from("!HHIIBBH", tcp)
        payload = tcp[(off >> 4) * 4:]
        with self.lock:
            c = self.conns.get(dport)
        if c is None or sport != self.guest_port:
            return
        self._tcp(c, seq, ack, flags, win, bytes(payload), t)

    def _tcp(self, c: Conn, seq: int, ack: int, flags: int, win: int, payload: bytes, t: int) -> None:
        if flags & RST:
            self._close(c)
            return
        if c.state == "syn_sent":
            if flags & SYN and flags & ACK and ack == (c.iss + 1) & MASK:
                c.rcv_nxt, c.snd_una, c.peer_win, c.state, c.last_ack_t = (seq + 1) & MASK, ack, win, "open", t
                self.pending.append(self._segment(c, c.snd_una, ACK))
            return
        if c.state != "open":
            return
        if flags & ACK:
            n = (ack - c.snd_una) & MASK
            if 0 < n <= c.sent + (1 if c.fin_sent else 0):
                d = min(n, c.sent)
                del c.buf[:d]
                c.sent -= d
                c.snd_una = ack
                c.last_ack_t = t
                if c.fin_sent and n > d:
                    c.fin_acked = True
            c.peer_win = win
        need_ack = False
        if payload:
            need_ack = True
            if seq == c.rcv_nxt:
                c.rcv_nxt = (c.rcv_nxt + len(payload)) & MASK
                c.to_host.append(payload)
                c.wake.set()
        if flags & FIN and (seq + len(payload)) & MASK == c.rcv_nxt and not c.peer_fin:
            c.rcv_nxt = (c.rcv_nxt + 1) & MASK
            c.peer_fin = True
            c.to_host.append(None)
            c.wake.set()
            need_ack = True
        if need_ack:
            self.pending.append(self._segment(c, (c.snd_una + c.sent + (1 if c.fin_sent else 0)) & MASK, ACK))
        if c.peer_fin and c.fin_acked:
            self._close(c, quiet=True)

    def _close(self, c: Conn, quiet: bool = False) -> None:
        c.state = "closed"
        with self.lock:
            self.conns.pop(c.sport, None)
        if not quiet:
            c.to_host.append(None)
            c.wake.set()
        try:
            if quiet:
                c.sock.close()
        except OSError:
            pass

    def _send(self, t: int) -> list[bytes]:
        out, self.pending = self.pending, []
        if self.head_mac is None:
            if self.conns and t - self.arp_t > RTO_NS:       # ask the head's MAC
                self.arp_t = t
                out.append(pad(BROADCAST + self.mac + struct.pack("!H", ETH_ARP)
                               + struct.pack("!HHBBH6s4s6s4s", 1, ETH_IP, 6, 4, 1, self.mac, self.ip, b"\0" * 6, self.head_ip)))
            return out
        with self.lock:
            conns = list(self.conns.values())
        for c in conns:
            if c.state == "new":
                c.iss = random.getrandbits(32)
                c.state, c.syn_t = "syn_sent", t
                out.append(self._segment(c, c.iss, SYN, opts=struct.pack("!BBH", 2, 4, MSS)))
            elif c.state == "syn_sent":
                if t - c.syn_t > RTO_NS:
                    c.syn_t = t
                    out.append(self._segment(c, c.iss, SYN, opts=struct.pack("!BBH", 2, 4, MSS)))
            elif c.state == "open":
                while c.inbox:
                    d = c.inbox.popleft()
                    if d is None:
                        c.host_eof = True
                    else:
                        c.buf += d
                outstanding = c.sent > 0 or (c.fin_sent and not c.fin_acked)
                if outstanding and t - c.last_ack_t > RTO_NS:          # go back
                    c.sent, c.last_ack_t = 0, t
                    if not c.fin_acked:
                        c.fin_sent = False
                win = min(c.peer_win, WINDOW)
                while c.sent < len(c.buf) and c.sent < win:
                    n = min(MSS, len(c.buf) - c.sent, win - c.sent)
                    seg = bytes(c.buf[c.sent:c.sent + n])
                    if c.sent == 0:
                        c.last_ack_t = t
                    out.append(self._segment(c, (c.snd_una + c.sent) & MASK, ACK | PSH, seg))
                    c.sent += n
                if c.host_eof and c.sent == len(c.buf) and not c.fin_sent:
                    out.append(self._segment(c, (c.snd_una + c.sent) & MASK, FIN | ACK))
                    c.fin_sent = True
                    c.last_ack_t = t
                if c.peer_fin and c.fin_acked:
                    self._close(c, quiet=True)
        return out

    def _segment(self, c: Conn, seq: int, flags: int, payload: bytes = b"", opts: bytes = b"") -> bytes:
        hl = 20 + len(opts)
        ack = c.rcv_nxt if flags & ACK else 0
        tcp = struct.pack("!HHIIBBHHH", c.sport, self.guest_port, seq & MASK, ack, (hl // 4) << 4, flags, WINDOW, 0, 0) + opts + payload
        cs = csum(struct.pack("!4s4sBBH", self.ip, self.head_ip, 0, 6, len(tcp)) + tcp)
        tcp = tcp[:16] + struct.pack("!H", cs) + tcp[18:]
        self.ip_id = (self.ip_id + 1) & 0xFFFF
        iph = struct.pack("!BBHHHBBH4s4s", 0x45, 0, 20 + len(tcp), self.ip_id, 0x4000, 64, 6, 0, self.ip, self.head_ip)
        iph = iph[:10] + struct.pack("!H", csum(iph)) + iph[12:]
        return pad(self.head_mac + self.mac + struct.pack("!H", ETH_IP) + iph + tcp)

    def summary(self) -> dict:
        return {"forwarded": dict(self.forwarded), "connections": self.connections,
                "head_mac": self.head_mac.hex(":") if self.head_mac else None}
