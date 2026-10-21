#!/usr/bin/env python3
"""
Gamepad-Bruecke: Xbox-Controller am iPhone (Browser, Gamepad API) -> WebSocket -> Python

PROTOTYP — ohne Panda. Zeigt nur an, was vom Handy ankommt.

    Xbox-Controller --BT--> iPhone (Safari, Webseite) --WebSocket/WLAN--> dieses Script

Verwendung
----------
    python scripts/gamepad_bridge.py            # http://<Laptop-IP>:8765
    python scripts/gamepad_bridge.py --https    # https://...  (selbstsigniertes Zertifikat)

Dann am iPhone (gleiches WLAN oder Laptop im iPhone-Hotspot) die angezeigte URL
oeffnen, Controller per Bluetooth koppeln und eine Taste druecken.
Safari kann fuer die Gamepad API HTTPS verlangen -> dann --https nehmen und die
Zertifikatswarnung einmal bestaetigen ("Details einblenden" -> "Website besuchen").

Totmann
-------
Kommt laenger als DEADMAN_S nichts vom Handy (WLAN weg, Display aus, Safari im
Hintergrund), gilt der Input als ungueltig: snapshot()["fresh"] == False.
Ein spaeterer Fahrzeug-Loop MUSS dann sofort deaktivieren (wie Taste B).

Wiederverwendung
----------------
    bridge = GamepadBridge(port=8765); bridge.start()
    s = bridge.snapshot()   # {"fresh": bool, "steer": -1..1, "gas": 0..1, "brake": 0..1,
                            #  "a": bool, "b": bool, ...}
    bridge.set_status({"HCA": "active"})   # wird auf dem Handy angezeigt

Nur Python-Standardbibliothek (+ cryptography fuer --https).
"""

from __future__ import annotations

import argparse
import base64
import datetime
import hashlib
import ipaddress
import json
import os
import socket
import ssl
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# ─── Konfiguration ─────────────────────────────────────────────────────────────

DEFAULT_PORT = 8765
DEADMAN_S    = 0.2     # so lange ohne Nachricht vom Handy -> Input ungueltig
SOCK_TIMEOUT = 2.0     # Verbindung gilt als tot, wenn so lange gar nichts kommt
HTML_PATH    = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gamepad_bridge.html")
CERT_DIR     = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".certs")

_WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

# WebSocket-Opcodes (RFC 6455)
OP_CONT, OP_TEXT, OP_BIN, OP_CLOSE, OP_PING, OP_PONG = 0x0, 0x1, 0x2, 0x8, 0x9, 0xA


# ─── Minimaler WebSocket (RFC 6455, nur was wir brauchen) ──────────────────────

def ws_accept_key(key: str) -> str:
    return base64.b64encode(hashlib.sha1((key + _WS_GUID).encode()).digest()).decode()


def ws_read_frame(rfile) -> tuple[int, bytes]:
    """Liest einen (ggf. fragmentierten) Frame. Returns (opcode, payload)."""
    opcode_first = None
    payload = b""
    while True:
        hdr = rfile.read(2)
        if len(hdr) < 2:
            raise ConnectionError("Verbindung geschlossen")
        b1, b2 = hdr
        fin, opcode = b1 & 0x80, b1 & 0x0F
        length = b2 & 0x7F
        if length == 126:
            length = struct.unpack(">H", rfile.read(2))[0]
        elif length == 127:
            length = struct.unpack(">Q", rfile.read(8))[0]
        mask = rfile.read(4) if b2 & 0x80 else b""
        data = rfile.read(length)
        if len(data) < length:
            raise ConnectionError("Frame unvollstaendig")
        if mask:
            data = bytes(c ^ mask[i % 4] for i, c in enumerate(data))
        if opcode >= 0x8:                 # Control-Frames sind nie fragmentiert
            return opcode, data
        if opcode_first is None:
            opcode_first = opcode
        payload += data
        if fin:
            return opcode_first, payload


def ws_write_frame(wfile, opcode: int, payload: bytes) -> None:
    n = len(payload)
    if n < 126:
        hdr = struct.pack(">BB", 0x80 | opcode, n)
    elif n < 65536:
        hdr = struct.pack(">BBH", 0x80 | opcode, 126, n)
    else:
        hdr = struct.pack(">BBQ", 0x80 | opcode, 127, n)
    wfile.write(hdr + payload)
    wfile.flush()


# ─── Bruecke ───────────────────────────────────────────────────────────────────

class GamepadBridge:
    """HTTP(S)-Server fuer die Webseite + WebSocket-Empfang der Controller-Werte.

    Nur EIN Handy steuert: eine neue Verbindung loest die alte ab."""

    def __init__(self, port: int = DEFAULT_PORT, https: bool = False,
                 deadman_s: float = DEADMAN_S):
        self.port = port
        self.https = https
        self.deadman_s = deadman_s
        self._lock = threading.Lock()
        self._active_conn = 0
        self._conn_counter = 0
        self._gp: dict | None = None
        self._last_rx = 0.0
        self._seq = -1
        self._rate_hz = 0.0
        self._rtt_ms = None
        self._client = None
        self._status: dict = {}
        self._server: ThreadingHTTPServer | None = None

    # ── oeffentliche API ──────────────────────────────────────────────────────

    def start(self) -> None:
        bridge = self

        class Handler(_Handler):
            pass
        Handler.bridge = bridge

        self._server = ThreadingHTTPServer(("0.0.0.0", self.port), Handler)
        self._server.daemon_threads = True
        if self.https:
            cert, key = ensure_self_signed_cert()
            ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ctx.load_cert_chain(cert, key)
            # Handshake erst im Handler-Thread -> ein haengender Client blockiert accept() nicht
            self._server.socket = ctx.wrap_socket(self._server.socket, server_side=True,
                                                  do_handshake_on_connect=False)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()

    def set_status(self, status: dict) -> None:
        """Freie Key/Value-Anzeige auf dem Handy (z.B. HCA-Status, Speed)."""
        with self._lock:
            self._status = dict(status)

    def snapshot(self) -> dict:
        """Aktueller Controller-Zustand. fresh=False -> NICHT verwenden (Totmann)."""
        with self._lock:
            age = time.monotonic() - self._last_rx if self._last_rx else float("inf")
            gp = self._gp
            fresh = gp is not None and age <= self.deadman_s
            snap = {
                "fresh":     fresh,
                "connected": self._active_conn != 0,
                "client":    self._client,
                "age_ms":    age * 1000.0,
                "rate_hz":   self._rate_hz,
                "rtt_ms":    self._rtt_ms,
                "seq":       self._seq,
                "name":      gp.get("id", "") if gp else "",
                "mapping":   gp.get("mapping", "") if gp else "",
            }
            # Werte nur liefern, wenn frisch -> Aufrufer kann nicht versehentlich alte nutzen
            for k in ("steer", "gas", "brake", "a", "b", "x", "y"):
                snap[k] = (gp.get(k, 0) if fresh else 0)
            return snap

    # ── intern (vom Handler aufgerufen) ───────────────────────────────────────

    def _connect(self, client: str) -> int:
        with self._lock:
            self._conn_counter += 1
            self._active_conn = self._conn_counter
            self._client = client
            self._gp = None
            self._last_rx = 0.0
            return self._conn_counter

    def _disconnect(self, conn_id: int) -> None:
        with self._lock:
            if self._active_conn == conn_id:
                self._active_conn = 0
                self._gp = None
                self._client = None

    def _is_active(self, conn_id: int) -> bool:
        with self._lock:
            return self._active_conn == conn_id

    def _on_message(self, conn_id: int, msg: dict) -> dict:
        now = time.monotonic()
        with self._lock:
            if self._active_conn != conn_id:
                return {"ack": msg.get("seq"), "error": "andere Verbindung aktiv"}
            if self._last_rx:
                dt = now - self._last_rx
                if dt > 0:
                    inst = 1.0 / dt
                    self._rate_hz = inst if self._rate_hz == 0 else 0.9 * self._rate_hz + 0.1 * inst
            self._last_rx = now
            self._seq = msg.get("seq", -1)
            self._rtt_ms = msg.get("rtt")
            gp = msg.get("gp")
            self._gp = _clean_gamepad(gp) if isinstance(gp, dict) else None
            return {"ack": self._seq, "status": self._status}


def _clean_gamepad(gp: dict) -> dict:
    """Werte vom Handy begrenzen — nie ungeprueft weiterreichen."""
    def num(k, lo, hi):
        try:
            v = float(gp.get(k, 0.0))
        except (TypeError, ValueError):
            return 0.0
        if v != v:   # NaN
            return 0.0
        return max(lo, min(hi, v))
    return {
        "id":      str(gp.get("id", ""))[:80],
        "mapping": str(gp.get("mapping", ""))[:20],
        "steer":   num("steer", -1.0, 1.0),
        "gas":     num("gas", 0.0, 1.0),
        "brake":   num("brake", 0.0, 1.0),
        "a":       bool(gp.get("a")),
        "b":       bool(gp.get("b")),
        "x":       bool(gp.get("x")),
        "y":       bool(gp.get("y")),
    }


class _Handler(BaseHTTPRequestHandler):
    bridge: GamepadBridge
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):   # kein Request-Log ins Terminal
        pass

    def do_GET(self):
        if self.path.split("?")[0] == "/ws":
            return self._websocket()
        if self.path.split("?")[0] in ("/", "/index.html"):
            try:
                with open(HTML_PATH, "rb") as f:
                    body = f.read()
            except OSError:
                self.send_error(500, "gamepad_bridge.html fehlt")
                return
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_error(404)

    def _websocket(self):
        key = self.headers.get("Sec-WebSocket-Key")
        if self.headers.get("Upgrade", "").lower() != "websocket" or not key:
            self.send_error(400, "WebSocket erwartet")
            return
        self.send_response(101, "Switching Protocols")
        self.send_header("Upgrade", "websocket")
        self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", ws_accept_key(key))
        self.end_headers()
        self.wfile.flush()

        self.connection.settimeout(SOCK_TIMEOUT)
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        bridge = self.bridge
        conn_id = bridge._connect(self.client_address[0])
        try:
            while bridge._is_active(conn_id):
                opcode, data = ws_read_frame(self.rfile)
                if opcode == OP_CLOSE:
                    ws_write_frame(self.wfile, OP_CLOSE, data[:2])
                    break
                if opcode == OP_PING:
                    ws_write_frame(self.wfile, OP_PONG, data)
                    continue
                if opcode != OP_TEXT:
                    continue
                try:
                    msg = json.loads(data.decode("utf-8"))
                except (ValueError, UnicodeDecodeError):
                    continue
                if not isinstance(msg, dict):
                    continue
                reply = bridge._on_message(conn_id, msg)
                ws_write_frame(self.wfile, OP_TEXT, json.dumps(reply).encode())
        except (ConnectionError, socket.timeout, OSError):
            pass
        finally:
            bridge._disconnect(conn_id)
            self.close_connection = True


# ─── HTTPS: selbstsigniertes Zertifikat ────────────────────────────────────────

def local_ips() -> list[str]:
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))   # kein echter Traffic, nur Routenwahl
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    return sorted(ip for ip in ips if not ip.startswith("127."))


def ensure_self_signed_cert() -> tuple[str, str]:
    """Erzeugt (einmalig) ein selbstsigniertes Zertifikat fuer die lokalen IPs."""
    cert_path = os.path.join(CERT_DIR, "gamepad_bridge.crt")
    key_path = os.path.join(CERT_DIR, "gamepad_bridge.key")
    ips = local_ips()
    marker = os.path.join(CERT_DIR, "ips.txt")
    if os.path.exists(cert_path) and os.path.exists(key_path) and os.path.exists(marker):
        with open(marker) as f:
            if f.read().split() == ips:
                return cert_path, key_path
    try:
        from cryptography import x509
        from cryptography.hazmat.primitives import hashes, serialization
        from cryptography.hazmat.primitives.asymmetric import ec
        from cryptography.x509.oid import NameOID
    except ImportError:
        sys.exit("Fuer --https wird 'cryptography' gebraucht: pip install cryptography")

    os.makedirs(CERT_DIR, exist_ok=True)
    key = ec.generate_private_key(ec.SECP256R1())
    name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "gamepad-bridge")])
    san = [x509.DNSName("localhost")] + [x509.IPAddress(ipaddress.ip_address(ip)) for ip in ips]
    now = datetime.datetime.now(datetime.timezone.utc)
    cert = (x509.CertificateBuilder()
            .subject_name(name).issuer_name(name)
            .public_key(key.public_key())
            .serial_number(x509.random_serial_number())
            .not_valid_before(now - datetime.timedelta(days=1))
            .not_valid_after(now + datetime.timedelta(days=365))
            .add_extension(x509.SubjectAlternativeName(san), critical=False)
            .sign(key, hashes.SHA256()))
    with open(key_path, "wb") as f:
        f.write(key.private_bytes(serialization.Encoding.PEM,
                                  serialization.PrivateFormat.PKCS8,
                                  serialization.NoEncryption()))
    with open(cert_path, "wb") as f:
        f.write(cert.public_bytes(serialization.Encoding.PEM))
    with open(marker, "w") as f:
        f.write(" ".join(ips))
    return cert_path, key_path


# ─── Standalone-Anzeige ────────────────────────────────────────────────────────

def _bar(v: float, width: int = 10, signed: bool = False) -> str:
    if signed:
        half = width // 2
        n = int(round(abs(v) * half))
        left = " " * (half - n) + "#" * n if v < 0 else " " * half
        right = "#" * n + " " * (half - n) if v > 0 else " " * half
        return f"[{left}|{right}]"
    n = int(round(v * width))
    return "[" + "#" * n + " " * (width - n) + "]"


def main() -> None:
    parser = argparse.ArgumentParser(description="Gamepad-Bruecke iPhone-Browser -> Python (Prototyp)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--https", action="store_true",
                        help="HTTPS mit selbstsigniertem Zertifikat (falls Safari die Gamepad API "
                             "nur ueber HTTPS freigibt).")
    args = parser.parse_args()

    bridge = GamepadBridge(port=args.port, https=args.https)
    try:
        bridge.start()
    except OSError as e:
        sys.exit(f"Port {args.port} nicht verfuegbar: {e}")

    scheme = "https" if args.https else "http"
    print("Gamepad-Bruecke (Prototyp, ohne Panda)")
    print("  Am iPhone oeffnen:")
    for ip in local_ips() or ["<Laptop-IP>"]:
        print(f"    {scheme}://{ip}:{args.port}")
    print(f"  Totmann: {DEADMAN_S*1000:.0f} ms ohne Nachricht -> Input ungueltig")
    print("  Windows-Firewall: Python beim ersten Start fuer private Netzwerke erlauben.")
    print("  Ctrl+C beendet.\n")

    was_fresh = False
    try:
        while True:
            s = bridge.snapshot()
            if s["fresh"] != was_fresh:
                print("\n>>> " + ("Controller-Input OK" if s["fresh"] else
                                  "TOTMANN: kein frischer Input"), flush=True)
                was_fresh = s["fresh"]
            if not s["connected"]:
                line = "warte auf Handy ..."
            elif not s["fresh"]:
                line = (f"Handy {s['client']} verbunden, kein Controller-Input "
                        f"(Alter {min(s['age_ms'], 99999):.0f} ms)")
            else:
                rtt = f"{s['rtt_ms']:.0f}ms" if isinstance(s["rtt_ms"], (int, float)) else "?"
                line = (f"Lenk {_bar(s['steer'], signed=True)} {s['steer']:+.2f}  "
                        f"Gas {_bar(s['gas'])} Brems {_bar(s['brake'])}  "
                        f"{'A' if s['a'] else '.'}{'B' if s['b'] else '.'}  "
                        f"{s['rate_hz']:4.0f}Hz RTT {rtt}")
            print(f"\r{line:<110}", end="", flush=True)
            bridge.set_status({"Modus": "Prototyp (kein Panda)",
                               "Empfang": f"{s['rate_hz']:.0f} Hz"})
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nBeende.")
    finally:
        bridge.stop()


if __name__ == "__main__":
    main()
