#!/usr/bin/env python3
"""
ws_serial_bridge.py — WebSocket <-> USB-Serial JSON-RPC 2.0 Bridge.
Allows the Web Dashboard (ws://127.0.0.1:81) to control real ESP32-S3 hardware
over USB-Serial (or test against MockTransport with --mock).
"""

import argparse
import asyncio
import os
import queue
import sys
import threading

# Ensure motion_client package is on sys.path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from motion_client.connection import MockTransport, SerialTransport

try:
    import websockets
except ImportError:
    print("[ERROR] Missing 'websockets' package. Run: pip install -r host-sdk/requirements.txt", file=sys.stderr)
    sys.exit(1)


class BridgeServer:
    def __init__(self, transport, host: str = "127.0.0.1", ws_port: int = 81):
        self.transport = transport
        self.host = host
        self.ws_port = ws_port
        self.clients = set()
        self.tx_queue: "queue.Queue[str]" = queue.Queue()
        self._stop_event = threading.Event()
        self._loop = None

    def _serial_rx_worker(self):
        while not self._stop_event.is_set():
            try:
                line = self.transport.read_line(timeout=0.05)
                if line:
                    stripped = line.strip()
                    if stripped and self._loop is not None:
                        asyncio.run_coroutine_threadsafe(self._broadcast(stripped), self._loop)
            except Exception as exc:
                if not self._stop_event.is_set():
                    print(f"[Bridge RX Error] {exc}", file=sys.stderr)
                break

    def _serial_tx_worker(self):
        while not self._stop_event.is_set():
            try:
                line = self.tx_queue.get(timeout=0.05)
                if not line.endswith("\n"):
                    line += "\n"
                self.transport.write_line(line)
            except queue.Empty:
                continue
            except Exception as exc:
                if not self._stop_event.is_set():
                    print(f"[Bridge TX Error] {exc}", file=sys.stderr)

    async def _broadcast(self, message: str):
        if not self.clients:
            return
        stale = []
        for ws in list(self.clients):
            try:
                await ws.send(message)
            except Exception:
                stale.append(ws)
        for ws in stale:
            self.clients.discard(ws)

    async def _ws_handler(self, websocket, *args):
        del args
        self.clients.add(websocket)
        print(f"[Bridge] Dashboard client connected ({len(self.clients)} active)")
        try:
            async for message in websocket:
                if isinstance(message, bytes):
                    message = message.decode("utf-8", errors="replace")
                for line in message.splitlines():
                    line = line.strip()
                    if line:
                        self.tx_queue.put(line)
        except Exception:
            pass
        finally:
            self.clients.discard(websocket)
            print(f"[Bridge] Dashboard client disconnected ({len(self.clients)} active)")

    async def run(self):
        self._loop = asyncio.get_running_loop()
        self.transport.open()

        rx_thread = threading.Thread(target=self._serial_rx_worker, daemon=True, name="Bridge-RX")
        tx_thread = threading.Thread(target=self._serial_tx_worker, daemon=True, name="Bridge-TX")
        rx_thread.start()
        tx_thread.start()

        print(f"[Bridge] WebSocket listening on ws://{self.host}:{self.ws_port}")
        try:
            async with websockets.serve(self._ws_handler, self.host, self.ws_port):
                await asyncio.Future()
        finally:
            self._stop_event.set()
            if self.transport.is_open():
                self.transport.close()


def main():
    parser = argparse.ArgumentParser(description="WebSocket <-> Serial JSON-RPC Bridge for Stepper-Motion-Core")
    parser.add_argument("--port", default=None, help="Serial port (e.g. COM3 or /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baudrate (default: 115200)")
    parser.add_argument("--mock", action="store_true", help="Use MockTransport instead of serial port")
    parser.add_argument("--host", default="127.0.0.1", help="WebSocket bind host (default: 127.0.0.1)")
    parser.add_argument("--ws-port", type=int, default=81, help="WebSocket port (default: 81)")
    args = parser.parse_args()

    use_mock = args.mock or (args.port is None)
    if use_mock:
        print("[Bridge] Starting in MockTransport mode (no hardware required)")
        transport = MockTransport()
    else:
        print(f"[Bridge] Connecting to serial port {args.port} at {args.baud} baud...")
        transport = SerialTransport(args.port, baudrate=args.baud, timeout=0.1)

    server = BridgeServer(transport, host=args.host, ws_port=args.ws_port)
    try:
        asyncio.run(server.run())
    except KeyboardInterrupt:
        print("\n[Bridge] Stopped.")


if __name__ == "__main__":
    main()
