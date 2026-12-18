"""TCP over the iPhone USB cable, through the Apple Mobile Device service (127.0.0.1:27015).

Needs the Apple Devices app (or iTunes) running on Windows. Standard library only.
"""

from __future__ import annotations

import plistlib
import socket
import struct
import threading

SERVICE = ("127.0.0.1", 27015)


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    data = b""
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            raise ConnectionError("Apple Mobile Device service closed the connection")
        data += chunk
    return data


def _request(sock: socket.socket, **message: object) -> dict:
    body = plistlib.dumps({"ClientVersionString": "rls", "ProgName": "rls", **message})
    sock.sendall(struct.pack("<IIII", 16 + len(body), 1, 8, 1) + body)
    size = struct.unpack("<IIII", _recv_exact(sock, 16))[0]
    return plistlib.loads(_recv_exact(sock, size - 16))


def connect_usb(port: int) -> socket.socket:
    """Open a TCP connection to `port` on the first iPhone attached by cable."""
    try:
        sock = socket.create_connection(SERVICE, 5)
    except OSError as exc:
        raise RuntimeError("Apple Mobile Device service not running: open the Apple Devices app") from exc
    try:
        devices = _request(sock, MessageType="ListDevices")["DeviceList"]
        usb = [d["DeviceID"] for d in devices if d["Properties"].get("ConnectionType") == "USB"]
        if not usb:
            raise RuntimeError("No iPhone on the USB cable")
        code = _request(sock, MessageType="Connect", DeviceID=usb[0], PortNumber=socket.htons(port))["Number"]
        if code:
            raise RuntimeError(f"iPhone refused port {port} (code {code}): is iMuninn open in the foreground?")
        sock.settimeout(None)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        return sock
    except BaseException:
        sock.close()
        raise


def _pump(src: socket.socket, dst: socket.socket) -> None:
    try:
        while data := src.recv(1 << 18):
            dst.sendall(data)
    except OSError:
        pass
    for s in (src, dst):
        try:
            s.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass


def forward(port: int) -> int:
    """Expose the phone's `port` on 127.0.0.1 for the life of the process; returns the local port."""
    connect_usb(port).close()  # fail here, with a clear message
    server = socket.create_server(("127.0.0.1", 0))

    def serve() -> None:
        while True:
            client, _ = server.accept()
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            try:
                phone = connect_usb(port)
            except (OSError, RuntimeError):
                client.close()
                continue
            for pair in ((client, phone), (phone, client)):
                threading.Thread(target=_pump, args=pair, daemon=True).start()

    threading.Thread(target=serve, daemon=True).start()
    return server.getsockname()[1]
