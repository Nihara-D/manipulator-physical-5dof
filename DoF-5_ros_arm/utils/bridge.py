#!/usr/bin/env python3
"""
Robot Arm Serial ↔ WebSocket Bridge
Connects the ESP32 (JSON over Serial) to the web GUI (JSON over WebSocket)

Usage:
    python bridge.py --port COM3 --baud 115200 --ws-port 8765

Then open gui.html in your browser.
"""

import asyncio
import serial
import serial.tools.list_ports
import websockets
import json
import argparse
import threading
import time
import logging
from typing import Set

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s"
)
log = logging.getLogger(__name__)

# ── Global state ──────────────────────────────────────────────────────────────
connected_clients: Set[websockets.WebSocketServerProtocol] = set()
serial_conn: serial.Serial | None = None
serial_lock = threading.Lock()
last_status: dict | None = None  # cached last status to send to new GUI connections

# ── Serial reader thread ───────────────────────────────────────────────────────
def serial_reader(loop: asyncio.AbstractEventLoop):
    """Runs in a background thread. Reads lines from Serial, broadcasts to all WS clients."""
    global last_status
    while True:
        try:
            if serial_conn and serial_conn.is_open:
                raw = serial_conn.readline()
                if raw:
                    line = raw.decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    log.debug(f"ESP32 → {line}")
                    try:
                        msg = json.loads(line)
                        if msg.get("type") == "status":
                            last_status = msg
                    except json.JSONDecodeError:
                        msg = {"type": "log", "msg": line}

                    # Broadcast to all GUI clients
                    payload = json.dumps(msg)
                    asyncio.run_coroutine_threadsafe(
                        broadcast(payload), loop
                    )
            else:
                time.sleep(0.5)
        except Exception as e:
            log.warning(f"Serial read error: {e}")
            time.sleep(1)


async def broadcast(message: str):
    if connected_clients:
        await asyncio.gather(
            *[client.send(message) for client in list(connected_clients)],
            return_exceptions=True
        )

# ── WebSocket handler ─────────────────────────────────────────────────────────
async def ws_handler(websocket, path=None):
    connected_clients.add(websocket)
    log.info(f"GUI connected ({len(connected_clients)} clients)")

    # Send cached status so GUI shows current state immediately
    if last_status:
        await websocket.send(json.dumps(last_status))
    else:
        # Ask ESP32 for status
        send_to_serial(json.dumps({"cmd": "status"}))

    try:
        async for raw_msg in websocket:
            log.debug(f"GUI → {raw_msg}")
            # Forward GUI command straight to ESP32
            send_to_serial(raw_msg)
    except websockets.exceptions.ConnectionClosed:
        pass
    finally:
        connected_clients.discard(websocket)
        log.info(f"GUI disconnected ({len(connected_clients)} clients)")


def send_to_serial(msg: str):
    global serial_conn
    with serial_lock:
        if serial_conn and serial_conn.is_open:
            try:
                serial_conn.write((msg + "\n").encode())
            except Exception as e:
                log.warning(f"Serial write error: {e}")
        else:
            log.warning("Serial not connected — command dropped")

# ── Serial connection ─────────────────────────────────────────────────────────
def open_serial(port: str, baud: int) -> serial.Serial:
    log.info(f"Opening serial port {port} at {baud} baud...")
    conn = serial.Serial(port, baud, timeout=1)
    time.sleep(2)  # Wait for ESP32 to reset
    return conn

def list_ports():
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("No serial ports found.")
    else:
        print("Available serial ports:")
        for p in ports:
            print(f"  {p.device}  — {p.description}")

# ── Main ──────────────────────────────────────────────────────────────────────
async def main(port: str, baud: int, ws_port: int):
    global serial_conn

    # Open serial
    serial_conn = open_serial(port, baud)
    log.info("Serial connected.")

    # Start serial reader thread
    loop = asyncio.get_event_loop()
    reader_thread = threading.Thread(target=serial_reader, args=(loop,), daemon=True)
    reader_thread.start()

    # Start WebSocket server
    log.info(f"WebSocket server listening on ws://localhost:{ws_port}")
    log.info(f"Open gui.html in your browser (no server needed — it's a local file).")

    async with websockets.serve(ws_handler, "0.0.0.0", ws_port):
        await asyncio.Future()  # Run forever


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Robot Arm Serial ↔ WebSocket Bridge")
    parser.add_argument("--port",    default=None,  help="Serial port (e.g. COM3 or /dev/ttyUSB0)")
    parser.add_argument("--baud",    default=115200, type=int)
    parser.add_argument("--ws-port", default=8765,  type=int, dest="ws_port")
    parser.add_argument("--list",    action="store_true", help="List available serial ports and exit")
    args = parser.parse_args()

    if args.list:
        list_ports()
        exit(0)

    if not args.port:
        print("ERROR: --port is required. Use --list to see available ports.")
        list_ports()
        exit(1)

    try:
        asyncio.run(main(args.port, args.baud, args.ws_port))
    except KeyboardInterrupt:
        log.info("Shutting down.")
    except serial.SerialException as e:
        log.error(f"Serial error: {e}")
        exit(1)
