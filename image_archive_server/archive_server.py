#!/usr/bin/env python3
"""Standalone HTTP Image Archive Server cho ESP32-S3 OV7670 Dual-POST.

Chuc nang:
  - Nhan anh JPEG tu ESP32 qua POST /archive?seq=...&dir=...&card_id=...&sent_at=...
  - Luu anh vao thu muc saved_images/ voi ten de doi chieu Serial Monitor:
      YYYYMMDD_HHMMSS_seq0001_IN_CARD001.jpg (hoac bo dir neu khong truyen)
  - Tra JSON {"saved": true, "filename": "...", "size": ..., "jpeg_valid": ...}
  - Cung cap GET /health de kiem tra nhanh server.

Khong can cai thu vien ngoai (chi dung thu vien chuan Python 3).
"""

from __future__ import annotations

import argparse
import json
import socket
import sys
import threading
import urllib.parse
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any


def configure_console_encoding() -> None:
    """Dam bao console Windows in tieng Viet khong bi loi encoding."""
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")


def get_local_lan_ips() -> list[str]:
    """Lay danh sach IPv4 LAN cua may tinh."""
    ips: list[str] = []
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            primary = s.getsockname()[0]
            if primary and not primary.startswith("127."):
                ips.append(primary)
    except OSError:
        pass

    try:
        hostname = socket.gethostname()
        for info in socket.getaddrinfo(hostname, None, socket.AF_INET):
            ip = info[4][0]
            if ip and not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except OSError:
        pass

    return ips or ["127.0.0.1"]


def sanitize_token(value: str, fallback: str, max_len: int = 32) -> str:
    """Lam sach chuoi de dat ten file an toan tren Windows/Linux."""
    cleaned = "".join(ch if (ch.isalnum() or ch in ("-", "_")) else "_" for ch in value.strip())
    cleaned = cleaned.strip("_")
    return cleaned[:max_len] if cleaned else fallback


def is_valid_jpeg_bytes(data: bytes) -> bool:
    """Kiem tra nhanh marker SOI (FF D8) va EOI (FF D9) cua JPEG."""
    return len(data) >= 4 and data[:2] == b"\xFF\xD8" and data[-2:] == b"\xFF\xD9"


class ArchiveState:
    """Quan ly luu file anh an toan da luong."""

    def __init__(self, output_dir: Path) -> None:
        self.output_dir = output_dir
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self.saved_count = 0

    def save_image(
        self,
        *,
        image_bytes: bytes,
        seq_raw: str,
        card_id_raw: str,
        sent_at_raw: str,
        client_ip: str,
        direction_raw: str = "",
    ) -> dict[str, Any]:
        now = datetime.now()
        received_at = now.strftime("%Y-%m-%d %H:%M:%S")
        stamp = now.strftime("%Y%m%d_%H%M%S")

        card_token = sanitize_token(card_id_raw, "CARD")
        dir_token = sanitize_token(direction_raw, "", 8).upper()
        try:
            seq_num = int(seq_raw)
            seq_token = f"seq{seq_num:04d}"
        except (TypeError, ValueError):
            seq_token = f"seq_{sanitize_token(seq_raw, '0000', 12)}"

        jpeg_valid = is_valid_jpeg_bytes(image_bytes)
        if dir_token:
            base_name = f"{stamp}_{seq_token}_{dir_token}_{card_token}"
        else:
            base_name = f"{stamp}_{seq_token}_{card_token}"

        with self._lock:
            candidate = self.output_dir / f"{base_name}.jpg"
            suffix = 2
            while candidate.exists():
                candidate = self.output_dir / f"{base_name}_{suffix}.jpg"
                suffix += 1
            candidate.write_bytes(image_bytes)
            self.saved_count += 1
            total_saved = self.saved_count

        print(
            f"[{received_at}] RECV from {client_ip} | seq={seq_raw or 'N/A'} "
            f"dir={direction_raw or 'N/A'} card_id={card_id_raw or 'N/A'} "
            f"sent_at={sent_at_raw or 'N/A'} | "
            f"{len(image_bytes)} bytes (jpeg_valid={jpeg_valid}) -> {candidate} "
            f"[total={total_saved}]",
            flush=True,
        )

        return {
            "saved": True,
            "filename": candidate.name,
            "size": len(image_bytes),
            "jpeg_valid": jpeg_valid,
            "received_at": received_at,
        }


def make_handler(state: ArchiveState) -> type[BaseHTTPRequestHandler]:
    class ArchiveRequestHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:
            # Tat log HTTP mac dinh de giu terminal sach se voi log RECV
            return

        def _send_json(self, status: HTTPStatus, payload: dict[str, Any]) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:
            parsed = urllib.parse.urlparse(self.path)
            if parsed.path == "/health":
                with state._lock:
                    count = state.saved_count
                self._send_json(
                    HTTPStatus.OK,
                    {
                        "status": "ok",
                        "saved_count": count,
                        "output_dir": str(state.output_dir),
                    },
                )
                return

            self._send_json(
                HTTPStatus.NOT_FOUND,
                {"error": "Not found", "endpoints": ["GET /health", "POST /archive"]},
            )

        def do_POST(self) -> None:
            parsed = urllib.parse.urlparse(self.path)
            if parsed.path != "/archive":
                self._send_json(
                    HTTPStatus.NOT_FOUND,
                    {"saved": False, "error": f"Unsupported endpoint: {parsed.path}"},
                )
                return

            raw_len = self.headers.get("Content-Length")
            if raw_len is None:
                self._send_json(
                    HTTPStatus.BAD_REQUEST,
                    {"saved": False, "error": "Missing Content-Length header"},
                )
                return

            try:
                content_length = int(raw_len)
            except ValueError:
                self._send_json(
                    HTTPStatus.BAD_REQUEST,
                    {"saved": False, "error": "Invalid Content-Length header"},
                )
                return

            if content_length <= 0:
                self._send_json(
                    HTTPStatus.BAD_REQUEST,
                    {"saved": False, "error": "Empty request body"},
                )
                return

            image_bytes = self.rfile.read(content_length)
            if len(image_bytes) != content_length:
                self._send_json(
                    HTTPStatus.BAD_REQUEST,
                    {"saved": False, "error": "Incomplete request body"},
                )
                return

            params = urllib.parse.parse_qs(parsed.query, keep_blank_values=True)
            seq_raw = params.get("seq", [""])[0]
            dir_raw = params.get("dir", [""])[0]
            card_id_raw = params.get("card_id", ["CARD"])[0]
            sent_at_raw = params.get("sent_at", [""])[0]
            client_ip = self.client_address[0] if self.client_address else "unknown"

            result = state.save_image(
                image_bytes=image_bytes,
                seq_raw=seq_raw,
                card_id_raw=card_id_raw,
                sent_at_raw=sent_at_raw,
                client_ip=client_ip,
                direction_raw=dir_raw,
            )
            self._send_json(HTTPStatus.OK, result)

    return ArchiveRequestHandler


def create_server(host: str, port: int, output_dir: Path) -> tuple[ThreadingHTTPServer, ArchiveState]:
    state = ArchiveState(output_dir)
    handler_cls = make_handler(state)
    server = ThreadingHTTPServer((host, port), handler_cls)
    return server, state


def main() -> None:
    configure_console_encoding()
    default_dir = Path(__file__).resolve().parent / "saved_images"

    parser = argparse.ArgumentParser(
        description="Server luu anh doc lap nhan POST /archive tu ESP32-S3 OV7670."
    )
    parser.add_argument("--host", default="0.0.0.0", help="Dia chi bind (mac dinh: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8090, help="Cong HTTP lang nghe (mac dinh: 8090)")
    parser.add_argument("--dir", type=Path, default=default_dir, help="Thu muc luu anh")
    args = parser.parse_args()

    output_dir = args.dir.resolve()
    server, _ = create_server(args.host, args.port, output_dir)

    print("=== Image Archive Server (ESP32-S3 OV7670) ===", flush=True)
    print(f"Thu muc luu anh : {output_dir}", flush=True)
    print(f"Bind            : {args.host}:{args.port}", flush=True)
    for ip in get_local_lan_ips():
        print(f"Archive URL     : http://{ip}:{args.port}/archive", flush=True)
        print(f"Health Check    : http://{ip}:{args.port}/health", flush=True)
    print("Dang cho anh tu ESP32... (Nhan Ctrl+C de dung)", flush=True)

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nDang tat server...", flush=True)
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
