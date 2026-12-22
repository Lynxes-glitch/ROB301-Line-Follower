#!/usr/bin/env python3
"""
STM32 Line Follower Web Control Panel Backend
Serves modern web UI on port 8080 and handles real-time WebSocket telemetry on port 8765.
"""

import asyncio
import functools
import http.server
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial required. Run: pip install pyserial")

try:
    from websockets.asyncio.server import serve
except ImportError:
    try:
        from websockets.server import serve
    except ImportError:
        sys.exit("websockets required. Run: pip install websockets")

BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / "static"
PROJECT_DIR = BASE_DIR.parent
PORT_BLE = Path("/tmp/c3-ble")
HTTP_PORT = 8080
WS_PORT = 8765
BIND_HOST = "127.0.0.1"  # switched to 0.0.0.0 by --lan

# Only single characters the firmware's UART ISR actually understands.
ALLOWED_CMDS = set("SsXxRrBb+=-_uUdD123456789qQaAeEcCwWzZgG")

connected_clients = set()
loop = None
serial_lock = threading.Lock()
current_serial = None
bridge_proc = None
current_ble_id = "RZ14"
bridge_connecting = False
bridge_permission_denied = False
current_pid = {"kp": 6.5, "ki": 0.05, "kd": 100.0}
current_speed = 85
current_mode = "AUTO"
current_manual_speeds = {"left": 0, "right": 0}
last_state = "STOPPED"

TELEMETRY_RE = re.compile(
    r"^(VALID|INVALID),STATE=(FOLLOW|STOPPED|REVERSE|MANUAL)"
    r"(?:,P=([0-9.]+),E=([+-]?[0-9.]+),C=([+-]?[0-9]+),L=([+-]?[0-9]+),R=([+-]?[0-9]+))?"
    r"(?:,LPPS=(\d+),RPPS=(\d+))?"
    r"(?:,LCNT=(?P<left_count>\d+),RCNT=(?P<right_count>\d+),IR=(?P<ir_mask>[0-9A-Fa-f]{2}))?"
    r"(?:,AKP=(?P<adaptive_kp>[+-]?[0-9.]+),ATRIM=(?P<adaptive_trim>[+-]?[0-9.]+))?"
    r"(?:,EL=(?P<left_level>[01]),ER=(?P<right_level>[01]))?"
)
BLE_ID_RE = re.compile(r"[0-9A-HJKMNP-TV-Z]{4}")
PID_RE = re.compile(r">> PID Kp=([0-9.]+)\s+Ki=([0-9.]+)\s+Kd=([0-9.]+)")
SPEED_RE = re.compile(r">> SPEED=([0-9]+)%")
MODE_RE = re.compile(r">> MODE=(AUTO|MANUAL)")
MANUAL_SPEED_RE = re.compile(r">> MANUAL L=([0-9]{1,3}) R=([0-9]{1,3})")
NAV_RE = re.compile(r">> NAV=([A-Z_]+),POINT=([A-D][1-8]),HEADING=([0-3])")


def get_local_ip():
    try:
        import socket
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


class StaticHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(STATIC_DIR), **kwargs)

    def end_headers(self):
        self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
        super().end_headers()

    def log_message(self, format, *args):
        pass  # Quiet HTTP logs


async def ws_broadcast(msg_dict):
    if not connected_clients:
        return
    raw = json.dumps(msg_dict)
    disconnected = set()
    for ws in list(connected_clients):
        try:
            await ws.send(raw)
        except Exception:
            disconnected.add(ws)
    connected_clients.difference_update(disconnected)


def broadcast_sync(msg_dict):
    global loop
    if loop and loop.is_running():
        asyncio.run_coroutine_threadsafe(ws_broadcast(msg_dict), loop)


def write_serial(data: bytes):
    global current_serial
    with serial_lock:
        if current_serial and current_serial.is_open:
            try:
                current_serial.write(data)
                return True
            except Exception as e:
                print(f"[Serial] Write error: {e}")
    # Fallback to direct fd write on /tmp/c3-ble if port is valid
    if PORT_BLE.exists():
        try:
            fd = os.open(str(PORT_BLE), os.O_RDWR | os.O_NONBLOCK)
            os.write(fd, data)
            os.close(fd)
            return True
        except Exception:
            pass
    return False


def serial_reader_thread():
    global current_serial, last_state, current_speed, current_pid
    print("[Serial Thread] Started monitoring /tmp/c3-ble")
    
    while True:
        if not PORT_BLE.exists():
            time.sleep(0.5)
            continue

        try:
            with serial_lock:
                current_serial = serial.Serial(str(PORT_BLE), 115200, timeout=0.1)
            print("[Serial Thread] Opened /tmp/c3-ble successfully")
            if bridge_proc is None:
                broadcast_sync({"type": "ble_status", "status": "connected", "id": current_ble_id})
                write_serial(b'g?')

            buf = ""
            while PORT_BLE.exists():
                try:
                    with serial_lock:
                        if not current_serial or not current_serial.is_open:
                            break
                        chunk = current_serial.read(256)
                    if not chunk:
                        time.sleep(0.01)
                        continue
                    buf += chunk.decode("utf-8", errors="ignore")
                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)
                        line = line.strip()
                        if line:
                            parse_and_broadcast_line(line)
                except (serial.SerialException, OSError):
                    if not PORT_BLE.exists():
                        break
                    time.sleep(0.05)

        except Exception as e:
            print(f"[Serial Thread] Error on /tmp/c3-ble: {e}")
            time.sleep(0.5)
        finally:
            with serial_lock:
                if current_serial and current_serial.is_open:
                    try:
                        current_serial.close()
                    except Exception:
                        pass
                current_serial = None
            if bridge_proc is None and not PORT_BLE.exists():
                broadcast_sync({"type": "ble_status", "status": "disconnected", "id": current_ble_id})
            time.sleep(0.5)


def parse_and_broadcast_line(line: str):
    global last_state, current_pid, current_speed, current_mode, current_manual_speeds

    m_nav = NAV_RE.fullmatch(line)
    if m_nav:
        broadcast_sync({"type": "navigation", "status": m_nav.group(1), "point": m_nav.group(2), "heading": int(m_nav.group(3))})
        return

    m_mode = MODE_RE.search(line)
    if m_mode:
        current_mode = m_mode.group(1)
        broadcast_sync({"type": "mode", "mode": current_mode, "raw": line})
        return

    m_manual = MANUAL_SPEED_RE.search(line)
    if m_manual:
        current_manual_speeds = {"left": int(m_manual.group(1)), "right": int(m_manual.group(2))}
        broadcast_sync({"type": "manual_speeds", "speeds": current_manual_speeds, "raw": line})
        return

    # 1. Check PID update
    m_pid = PID_RE.search(line)
    if m_pid:
        current_pid = {
            "kp": float(m_pid.group(1)),
            "ki": float(m_pid.group(2)),
            "kd": float(m_pid.group(3))
        }
        broadcast_sync({"type": "pid", "data": current_pid, "raw": line})
        return

    # 2. Check Speed update
    m_spd = SPEED_RE.search(line)
    if m_spd:
        current_speed = int(m_spd.group(1))
        broadcast_sync({"type": "speed", "speed": current_speed, "raw": line})
        return

    # 3. Check Telemetry update
    m_tel = TELEMETRY_RE.search(line)
    if m_tel:
        valid_str = m_tel.group(1)
        state_str = m_tel.group(2)
        last_state = state_str
        
        is_valid = (valid_str == "VALID")
        p = float(m_tel.group(3)) if is_valid and m_tel.group(3) else None
        e = float(m_tel.group(4)) if is_valid and m_tel.group(4) else None
        c = int(m_tel.group(5)) if m_tel.group(5) else 0
        l = int(m_tel.group(6)) if m_tel.group(6) else 0
        r = int(m_tel.group(7)) if m_tel.group(7) else 0

        broadcast_sync({
            "type": "telemetry",
            "valid": is_valid,
            "state": state_str,
            "position": p,
            "error": e,
            "correction": c,
            "left_pwm": l,
            "right_pwm": r,
            "left_pps": int(m_tel.group(8)) if m_tel.group(8) is not None else None,
            "right_pps": int(m_tel.group(9)) if m_tel.group(9) is not None else None,
            "left_count": int(m_tel["left_count"]) if m_tel["left_count"] is not None else None,
            "right_count": int(m_tel["right_count"]) if m_tel["right_count"] is not None else None,
            "left_level": int(m_tel["left_level"]) if m_tel["left_level"] is not None else None,
            "right_level": int(m_tel["right_level"]) if m_tel["right_level"] is not None else None,
            "ir_mask": int(m_tel["ir_mask"], 16) if m_tel["ir_mask"] is not None else None,
            "adaptive_kp": float(m_tel["adaptive_kp"]) if m_tel["adaptive_kp"] is not None else None,
            "adaptive_trim": float(m_tel["adaptive_trim"]) if m_tel["adaptive_trim"] is not None else None,
            "raw": line
        })
        return

    # 4. Fallback raw log
    broadcast_sync({"type": "log", "text": line})


def start_ble_bridge(sticker_id: str):
    global bridge_proc, current_ble_id, bridge_connecting, bridge_permission_denied
    if not BLE_ID_RE.fullmatch(sticker_id):
        broadcast_sync({"type": "bridge_log", "text": "Enter the four characters from the BLE sticker."})
        broadcast_sync({"type": "ble_status", "status": ble_status(), "id": current_ble_id})
        return

    if bridge_proc is None and PORT_BLE.exists():
        if sticker_id != current_ble_id:
            broadcast_sync({"type": "bridge_log",
                            "text": "Stop the external BLE bridge in its terminal before switching robots."})
        broadcast_sync({"type": "ble_status", "status": "connected", "id": current_ble_id})
        return
    if bridge_proc and bridge_proc.poll() is None and sticker_id == current_ble_id:
        broadcast_sync({"type": "ble_status", "status": ble_status(), "id": current_ble_id})
        return

    stop_ble_bridge()
    current_ble_id = sticker_id
    bridge_connecting = True
    broadcast_sync({"type": "ble_status", "status": "connecting", "id": sticker_id})

    connect_script = PROJECT_DIR / "DAY 1" / "connect.py"
    cmd = [sys.executable, "-u", str(connect_script), sticker_id, "--scan-seconds", "8", "--show-seen"]
    try:
        proc = subprocess.Popen(cmd, cwd=PROJECT_DIR, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, start_new_session=True)
        bridge_proc = proc
    except OSError as exc:
        bridge_connecting = False
        broadcast_sync({"type": "bridge_log", "text": f"BLE bridge failed to start: {exc}"})
        broadcast_sync({"type": "ble_status", "status": "disconnected", "id": sticker_id})
        return

    def monitor_bridge():
        global bridge_connecting, bridge_permission_denied
        with proc.stdout:
            for line in proc.stdout:
                if bridge_proc is not proc:
                    break
                message = line.strip()
                print(f"[BLE {sticker_id}] {message}")
                broadcast_sync({"type": "bridge_log", "text": message})
                if message.startswith("Bluetooth permission denied."):
                    bridge_permission_denied = True
                elif message.endswith("Running main loop!"):
                    bridge_connecting = False
                    broadcast_sync({"type": "ble_status", "status": "connected", "id": sticker_id})
                    write_serial(b'g?')
                elif message.startswith("BLE bridge stopped"):
                    bridge_connecting = True
                    broadcast_sync({"type": "ble_status", "status": "connecting", "id": sticker_id})
        proc.wait()
        if bridge_proc is proc:
            bridge_connecting = False
            broadcast_sync({"type": "ble_status", "status": ble_status(), "id": sticker_id})

    threading.Thread(target=monitor_bridge, daemon=True).start()


def ble_status():
    if bridge_permission_denied:
        return "permission_denied"
    if bridge_connecting:
        return "connecting"
    return "connected" if PORT_BLE.exists() else "disconnected"


def stop_ble_bridge():
    global bridge_proc, current_serial, bridge_connecting, bridge_permission_denied
    proc = bridge_proc
    bridge_proc = None
    bridge_connecting = False
    bridge_permission_denied = False

    with serial_lock:
        if current_serial:
            current_serial.close()
            current_serial = None

    if proc and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait()


async def ws_handler(websocket):
    global current_mode, current_manual_speeds
    connected_clients.add(websocket)
    print(f"[WS] Client connected ({len(connected_clients)} active)")

    # Send initial status
    await websocket.send(json.dumps({
        "type": "init",
        "ble_status": ble_status(),
        "ble_id": current_ble_id,
        "pid": current_pid,
        "speed": current_speed,
        "mode": current_mode,
        "manual_speeds": current_manual_speeds,
        "state": last_state
    }))

    try:
        async for raw_msg in websocket:
            try:
                data = json.loads(raw_msg)
                msg_type = data.get("type")

                if msg_type == "cmd":
                    cmd = data.get("cmd", "")
                    if isinstance(cmd, str) and len(cmd) == 1 and cmd in ALLOWED_CMDS:
                        write_serial(cmd.encode("ascii"))
                        print(f"[Cmd] Sent char: {cmd}")
                    else:
                        print(f"[Cmd] Rejected: {cmd!r}")

                elif msg_type == "navigate":
                    target = data.get("target", "")
                    start = data.get("start", "")
                    heading = data.get("heading", "")
                    if (isinstance(target, str) and re.fullmatch(r"[A-D][1-8]", target)
                            and isinstance(start, str) and re.fullmatch(r"[A-D][1-8]", start)
                            and heading in ("N", "E", "S", "W")):
                        if not write_serial(("@" + start + target + str("NESW".index(heading))).encode("ascii")):
                            await websocket.send(json.dumps({"type": "navigation", "status": "NOT_CONNECTED"}))

                elif msg_type == "connect_ble":
                    target_id = data.get("id")
                    if isinstance(target_id, str):
                        start_ble_bridge(target_id.strip().upper().removeprefix("C3-"))

                elif msg_type == "disconnect_ble":
                    if bridge_proc is None and PORT_BLE.exists():
                        await ws_broadcast({"type": "bridge_log", "text": "Stop the external BLE bridge in its terminal."})
                    else:
                        stop_ble_bridge()
                    await ws_broadcast({"type": "ble_status", "status": ble_status(), "id": current_ble_id})

                elif msg_type == "preset_speed":
                    val = str(data.get("preset", "7"))
                    if len(val) == 1 and val in "123456789":
                        write_serial(val.encode("ascii"))

                elif msg_type == "query_pid":
                    write_serial(b'g')

                elif msg_type == "set_mode":
                    mode = data.get("mode")
                    if mode in ("auto", "manual"):
                        requested_mode = "MANUAL" if mode == "manual" else "AUTO"
                        if write_serial(b'm' if mode == "manual" else b'f'):
                            current_mode = requested_mode
                            await ws_broadcast({"type": "mode", "mode": current_mode})

                elif msg_type == "motor_speed":
                    side = data.get("side")
                    speed = data.get("speed")
                    if side in ("left", "right") and isinstance(speed, int) and not isinstance(speed, bool) and 0 <= speed <= 100:
                        prefix = b'L' if side == "left" else b'T'
                        frame = prefix + f"{speed:03d}".encode("ascii")
                        if write_serial(frame):
                            current_manual_speeds[side] = speed
                            await ws_broadcast({"type": "manual_speeds", "speeds": current_manual_speeds})

            except Exception as e:
                print(f"[WS] Message handle error: {e}")
    finally:
        connected_clients.discard(websocket)
        print(f"[WS] Client disconnected ({len(connected_clients)} active)")


def run_http_server():
    server = http.server.ThreadingHTTPServer((BIND_HOST, HTTP_PORT), StaticHandler)
    print(f"[HTTP] Web Panel listening on:")
    print(f"       -> Local:   http://localhost:{HTTP_PORT}")
    if BIND_HOST == "0.0.0.0":
        print(f"       -> Network: http://{get_local_ip()}:{HTTP_PORT}  (LAN mode: anyone on this Wi-Fi can drive the robot)")
    else:
        print(f"       -> Network: disabled (use --lan for phone/tablet access)")
    server.serve_forever()


def allowed_origins():
    """Only the cockpit page itself may open the WebSocket.

    Stops any other website open in your browser from connecting to
    ws://localhost:8765 and sending motor commands. None = non-browser
    clients (scripts), which send no Origin header.
    """
    hosts = ["localhost", "127.0.0.1"]
    if BIND_HOST == "0.0.0.0":
        hosts.append(get_local_ip())
    return [f"http://{h}:{HTTP_PORT}" for h in hosts] + [None]


async def main(auto_connect=False):
    global loop
    loop = asyncio.get_running_loop()

    # Start serial reader background thread
    threading.Thread(target=serial_reader_thread, daemon=True).start()

    # Start HTTP server thread
    threading.Thread(target=run_http_server, daemon=True).start()

    # Start WebSocket server
    ws_server = await serve(ws_handler, BIND_HOST, WS_PORT, origins=allowed_origins())
    print(f"[WebSocket] Telemetry stream on ws://{BIND_HOST}:{WS_PORT}")

    if auto_connect:
        start_ble_bridge(current_ble_id)
    try:
        await asyncio.Future()  # run forever
    finally:
        stop_ble_bridge()


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Line Follower Cockpit Server")
    parser.add_argument("id", nargs="?", default="RZ14", help="Initial BLE ID (default: RZ14)")
    parser.add_argument("--auto-connect", action="store_true", help="Auto-connect BLE on launch")
    parser.add_argument("--lan", action="store_true",
                        help="Listen on all interfaces so phones/tablets on the same Wi-Fi can connect "
                             "(no authentication: anyone on the network can drive the robot)")
    args = parser.parse_args()

    current_ble_id = args.id.upper()
    if args.lan:
        BIND_HOST = "0.0.0.0"

    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    try:
        asyncio.run(main(args.auto_connect))
    except KeyboardInterrupt:
        print("\n[Shutdown] Stopping servers...")
