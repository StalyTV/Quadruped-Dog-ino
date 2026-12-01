#!/usr/bin/env python3
"""Serve the browser tools over HTTPS, and bridge them to the Arduino.

    ~/.platformio/penv/bin/python tools/serve.py

Run it with PlatformIO's interpreter rather than the system one: it already has
pyserial, so nothing needs installing. Without pyserial the pages are still
served, the serial half simply reports itself unavailable.

Two jobs.

Static files over TLS, because a phone needs the camera and the camera needs a
secure context. localhost is exempt from that rule whether or not it is
encrypted; nothing else is, so http://192.168.x.x loads the page but has no
getUserMedia at all. A self-signed certificate is generated on first run with
the machine's current LAN address in its subjectAltName.

And a serial bridge. The phone cannot reach the Arduino, so the automatic
calibration sequence has to be relayed: the browser decides what to command and
what it measured, this passes the lines both ways over USB.

Opening a serial port resets the Mega, which clears anything it had recorded,
so the port is opened once at startup and held. Close any pio device monitor
first, since only one process can hold it.
"""

import glob
import http.server
import json
import pathlib
import socket
import ssl
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque

PORT = 8443
BAUD = 115200
HERE = pathlib.Path(__file__).resolve().parent
CERTDIR = HERE / ".cert"
CERT = CERTDIR / "dev.crt"
KEY = CERTDIR / "dev.key"

try:
    import serial
    import serial.tools.list_ports
    HAVE_SERIAL = True
except ImportError:
    HAVE_SERIAL = False


# ----------------------------------------------------------------- serial

class Bridge:
    """One held-open serial port, with a reader thread behind it.

    A reader thread rather than reading on demand, because the Mega talks
    whenever it feels like it and a line that arrives while nobody is asking
    would otherwise sit in the driver buffer and turn up attached to the front
    of the next command's reply.
    """

    def __init__(self):
        self.ser = None
        self.port = None
        self.error = None if HAVE_SERIAL else "pyserial not installed"
        self.lines = deque(maxlen=400)
        self.lock = threading.Lock()

    @staticmethod
    def candidates():
        if not HAVE_SERIAL:
            return []
        seen = [p.device for p in serial.tools.list_ports.comports()]
        # macOS lists both cu and tty for the same device; cu is the one that
        # does not block waiting for carrier detect.
        return sorted(set(seen) | set(glob.glob("/dev/cu.usbmodem*")))

    def open(self, port=None):
        self.close()
        if not HAVE_SERIAL:
            return False
        if port is None:
            found = [p for p in self.candidates() if "usbmodem" in p or "ACM" in p]
            if not found:
                self.error = "no Arduino found"
                return False
            port = found[0]
        try:
            self.ser = serial.Serial(port, BAUD, timeout=0.1)
            self.port = port
            self.error = None
            threading.Thread(target=self._reader, daemon=True).start()
            time.sleep(2.0)          # the board resets on open; let it boot
            return True
        except Exception as e:
            self.ser = None
            self.error = str(e)
            return False

    def close(self):
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def _reader(self):
        ser = self.ser
        buf = b""
        while ser and ser.is_open:
            try:
                chunk = ser.read(256)
            except Exception:
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.decode("utf-8", "replace").rstrip("\r")
                with self.lock:
                    self.lines.append(text)

    def send(self, cmd, wait_ms=250):
        if not self.ser:
            return None
        with self.lock:
            self.lines.clear()
        self.ser.write((cmd + "\n").encode())
        self.ser.flush()
        time.sleep(wait_ms / 1000.0)
        with self.lock:
            return list(self.lines)


bridge = Bridge()


# ------------------------------------------------------------------- http

class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **kw):
        super().__init__(*a, directory=str(HERE), **kw)

    def log_message(self, fmt, *args):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/api/serial/status":
            return self._json({
                "available": HAVE_SERIAL,
                "connected": bridge.ser is not None,
                "port": bridge.port,
                "error": bridge.error,
                "ports": bridge.candidates(),
            })
        return super().do_GET()

    def do_POST(self):
        n = int(self.headers.get("Content-Length", 0) or 0)
        try:
            req = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self._json({"error": "bad json"}, 400)

        if self.path == "/api/serial/open":
            ok = bridge.open(req.get("port") or None)
            return self._json({"ok": ok, "port": bridge.port, "error": bridge.error})

        if self.path == "/api/serial/close":
            # Letting go without stopping the server, so the board can be
            # reflashed mid-session. Holding the port makes avrdude time out
            # with nothing to say about why, which is a miserable ten minutes.
            bridge.close()
            bridge.port = None
            bridge.error = "released, press Connect to take it back"
            return self._json({"ok": True})

        if self.path == "/api/serial/cmd":
            if not bridge.ser:
                return self._json({"error": bridge.error or "not connected"}, 503)
            cmd = str(req.get("cmd", ""))[:120]
            wait = min(int(req.get("wait_ms", 250)), 4000)
            out = bridge.send(cmd, wait)
            return self._json({"sent": cmd, "lines": out})

        return self._json({"error": "unknown endpoint"}, 404)


# ------------------------------------------------------------------- tls

def lan_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))       # sends nothing, only picks a route
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def ensure_cert(ip):
    if CERT.exists() and KEY.exists():
        return
    CERTDIR.mkdir(exist_ok=True)
    conf = f"""
[req]
distinguished_name = dn
x509_extensions    = v3
prompt             = no
[dn]
CN = {ip}
[v3]
subjectAltName   = IP:{ip}, DNS:localhost, IP:127.0.0.1
basicConstraints = critical, CA:FALSE
keyUsage         = digitalSignature, keyEncipherment
extendedKeyUsage = serverAuth
"""
    with tempfile.NamedTemporaryFile("w", suffix=".cnf", delete=False) as f:
        f.write(conf)
        path = f.name
    print(f"generating a self-signed certificate for {ip}")
    try:
        subprocess.run(
            ["openssl", "req", "-x509", "-newkey", "rsa:2048", "-sha256",
             "-days", "825", "-nodes",
             "-keyout", str(KEY), "-out", str(CERT), "-config", path],
            check=True, capture_output=True)
    except FileNotFoundError:
        sys.exit("openssl not found, so a certificate cannot be generated")
    except subprocess.CalledProcessError as e:
        sys.exit("openssl failed:\n" + e.stderr.decode(errors="replace"))


def main():
    ip = lan_ip()
    ensure_cert(ip)

    print()
    if not HAVE_SERIAL:
        print("  pyserial is missing, so the serial bridge is off and automatic")
        print("  calibration will not run. Use PlatformIO's interpreter instead:")
        print("    ~/.platformio/penv/bin/python tools/serve.py")
    elif bridge.open(sys.argv[1] if len(sys.argv) > 1 else None):
        print(f"  Arduino on {bridge.port} at {BAUD}")
        print("  It resets when this opens the port, so anything it had")
        print("  recorded is gone. Close any pio device monitor first.")
    else:
        print(f"  no Arduino: {bridge.error}")
        print("  The pages still work; automatic calibration will not.")

    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(CERT, KEY)
    httpd = http.server.ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    httpd.socket = ctx.wrap_socket(httpd.socket, server_side=True)

    print()
    print(f"  on this machine   https://localhost:{PORT}/angle-meter/")
    print(f"  on your phone     https://{ip}:{PORT}/angle-meter/")
    print()
    print("  The phone will warn that the certificate is untrusted. It is, and")
    print("  that is expected. Proceed; the origin then counts as secure and")
    print("  the camera works.")
    print()
    print("  Reachable by anything on this network while it runs, and while the")
    print("  bridge is up that includes moving the servos. Ctrl-C to stop.")
    print()

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        bridge.close()
        print("stopped")


if __name__ == "__main__":
    main()
