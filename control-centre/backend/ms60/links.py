"""Links between the control centre and the gateway buoy.

The gateway buoy is a Heltec WiFi LoRa 32 V3 on the same radio settings as the
boats (868.1 MHz, SF9, BW 125 kHz, CR 4/5, sync word 0x12). It does no
decryption: it passes raw frames both ways, one per line:

    buoy -> centre   RX <hex frame> <rssi dBm> <snr dB>\\n
    centre -> buoy   TX <hex frame>\\n

over USB serial (SerialLink) or over LTE-M / satellite as UDP datagrams
(UdpLink). See gateway-bridge/ for the buoy sketch.
"""
from __future__ import annotations

import asyncio
import threading


def parse_line(line: str):
    parts = line.strip().split()
    if len(parts) >= 2 and parts[0] == "RX":
        try:
            raw = bytes.fromhex(parts[1])
        except ValueError:
            return None
        rssi = float(parts[2]) if len(parts) > 2 else None
        snr = float(parts[3]) if len(parts) > 3 else None
        return raw, rssi, snr
    return None


class SerialLink:
    def __init__(self, port: str, baud: int = 115200):
        import serial  # pyserial
        self.ser = serial.Serial(port, baud, timeout=0.2)
        self.inbox = []
        self.lock = threading.Lock()
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b""
        while True:
            buf += self.ser.read(256)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                p = parse_line(line.decode(errors="ignore"))
                if p:
                    with self.lock:
                        self.inbox.append(p)

    def send(self, raw: bytes):
        self.ser.write(b"TX " + raw.hex().encode() + b"\n")

    def poll(self):
        with self.lock:
            out, self.inbox = self.inbox, []
        return out


class UdpLink(asyncio.DatagramProtocol):
    """Listens on host:port; replies go to the address the buoy last sent from."""
    def __init__(self):
        self.peer = None
        self.inbox = []
        self.transport = None

    @classmethod
    async def open(cls, host="0.0.0.0", port=1700):
        loop = asyncio.get_running_loop()
        link = cls()
        await loop.create_datagram_endpoint(lambda: link, local_addr=(host, port))
        return link

    def connection_made(self, transport):
        self.transport = transport

    def datagram_received(self, data, addr):
        self.peer = addr
        for line in data.decode(errors="ignore").splitlines():
            p = parse_line(line)
            if p:
                self.inbox.append(p)

    def send(self, raw: bytes):
        if self.transport and self.peer:
            self.transport.sendto(b"TX " + raw.hex().encode() + b"\n", self.peer)

    def poll(self):
        out, self.inbox = self.inbox, []
        return out
