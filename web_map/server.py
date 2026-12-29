#!/usr/bin/env python3
"""Live Drone GPS Map Server for taydieukhiens3 (ESP32-S3 USB CSV -> Web Map).

- Reads the 10 Hz CSV stream from ESP32-S3 over USB Serial (115200 baud).
- Serves a responsive live map UI on http://0.0.0.0:8787 (PC + Phone over Wi-Fi).
- Streams telemetry updates in real time via Server-Sent Events (/api/stream).
- Includes a built-in Demo Simulator mode for indoor testing before GPS fix.
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import os
import queue
import socket
import sys
import threading
import time
import urllib.request
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

import serial
import serial.tools.list_ports

HERE = Path(__file__).resolve().parent
INDEX_PATH = HERE / "index.html"
LAST_POS_PATH = HERE / "last_position.json"
BAUD_RATE = 115200
DEFAULT_HTTP_PORT = 8787

# Default demo coordinate (Hanoi area) when testing indoors without GPS fix
DEMO_BASE_LAT = 21.028511
DEMO_BASE_LON = 105.804817


def wgs84_scales(lat_deg: float) -> tuple[float, float]:
    """Meters per degree (North, East) on WGS-84 ellipsoid."""
    rad = math.pi / 180.0
    s = math.sin(lat_deg * rad)
    d = 1.0 - 0.00669437999014 * s * s
    m_per_deg_lat = rad * 6378137.0 * (1.0 - 0.00669437999014) / (d * math.sqrt(d))
    m_per_deg_lon = rad * 6378137.0 * math.cos(lat_deg * rad) / math.sqrt(d)
    return m_per_deg_lat, m_per_deg_lon


def wrap_lon(lon: float) -> float:
    return (lon + 180.0) % 360.0 - 180.0


def parse_int(val: str | None, default: int = 0) -> int:
    if not val:
        return default
    try:
        return int(val)
    except ValueError:
        return default


def parse_float(val: str | None, default: float | None = None) -> float | None:
    if not val:
        return default
    try:
        x = float(val)
        return x if math.isfinite(x) else default
    except ValueError:
        return default


def get_lan_ips() -> list[str]:
    ips: set[str] = set()
    try:
        hostname = socket.gethostname()
        for info in socket.getaddrinfo(hostname, None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith("127.") and not ip.startswith("169.254."):
                ips.add(ip)
    except OSError:
        pass
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            ip = s.getsockname()[0]
            if not ip.startswith("127."):
                ips.add(ip)
    except OSError:
        pass
    return sorted(ips)


def list_serial_ports() -> list[dict]:
    result = []
    for p in serial.tools.list_ports.comports():
        is_espressif = (p.vid == 0x303A)
        desc = p.description or p.device
        hwid = (p.hwid or "").upper()
        is_bluetooth = ("BLUETOOTH" in desc.upper()) or ("BTHENUM" in hwid)
        is_usb = is_espressif or (p.vid is not None) or ("USB" in hwid) or ("USB" in desc.upper())
        result.append({
            "device": p.device,
            "description": desc,
            "vid": p.vid,
            "pid": p.pid,
            "isEsp32": is_espressif,
            "isUsb": is_usb and not is_bluetooth,
            "isBluetooth": is_bluetooth,
        })
    result.sort(key=lambda item: (not item["isEsp32"], not item["isUsb"], item["isBluetooth"], item["device"]))
    return result


def pick_auto_port(preferred: str | None = None) -> str | None:
    ports = list_serial_ports()
    if not ports:
        return None
    if preferred:
        for p in ports:
            if p["device"].upper() == preferred.upper():
                return p["device"]
        return None
    for p in ports:
        if p["isEsp32"]:
            return p["device"]
    for p in ports:
        if p["isUsb"]:
            return p["device"]
    return None


class TelemetryHub:
    def __init__(self, initial_port: str | None = None, http_port: int = DEFAULT_HTTP_PORT):
        self.lock = threading.Lock()
        self.http_port = http_port
        self.requested_port: str | None = initial_port  # None = AUTO
        self.connected_port: str | None = None
        self.serial_status: str = "Đang tìm cổng USB tay cầm..."
        self.serial_connected: bool = False
        self.demo_mode: bool = False

        self.home: list[float] | None = None
        self._was_armed: bool | None = None
        self.my_location: dict | None = None
        self.last_real_fix: dict | None = None
        self._last_fix_dirty: bool = False
        self._last_disk_save_mono: float = 0.0
        self.valid_fix_streak: int = 0
        self.trace: collections.deque[list[float]] = collections.deque(maxlen=3000)
        self.last_heading_deg: float | None = None
        self.last_row_mono: float | None = None
        self.rows_received: int = 0
        self.telemetry: dict = {}

        self._subscribers: list[queue.Queue[str]] = []
        self._port_change_event = threading.Event()
        self._load_last_position()

    def subscribe(self) -> queue.Queue[str]:
        q: queue.Queue[str] = queue.Queue(maxsize=3)
        with self.lock:
            self._subscribers.append(q)
            snap = self._build_state_unlocked()
        self._put_nowait(q, json.dumps(snap, ensure_ascii=False))
        return q

    def unsubscribe(self, q: queue.Queue[str]) -> None:
        with self.lock:
            if q in self._subscribers:
                self._subscribers.remove(q)

    @staticmethod
    def _put_nowait(q: queue.Queue[str], payload: str) -> None:
        if q.full():
            try:
                q.get_nowait()
            except queue.Empty:
                pass
        try:
            q.put_nowait(payload)
        except queue.Full:
            pass

    def broadcast(self) -> None:
        with self.lock:
            if not self._subscribers:
                return
            payload = json.dumps(self._build_state_unlocked(), ensure_ascii=False)
            subs = list(self._subscribers)
        for q in subs:
            self._put_nowait(q, payload)

    def set_port(self, port_name: str | None) -> None:
        with self.lock:
            self.demo_mode = False
            self.requested_port = None if (not port_name or port_name.upper() == "AUTO") else port_name.strip()
            self.serial_status = f"Đang chuyển sang {self.requested_port or 'AUTO'}..."
        self._port_change_event.set()
        self.broadcast()

    def set_demo(self, enabled: bool) -> None:
        with self.lock:
            self.demo_mode = enabled
            self.trace.clear()
            self.valid_fix_streak = 0
            if enabled:
                if self.my_location is not None:
                    self.home = [self.my_location["lat"], self.my_location["lon"]]
                else:
                    self.home = [DEMO_BASE_LAT, DEMO_BASE_LON]
                self.serial_status = "Chế độ Giả lập bay (Demo)"
            else:
                self._restore_from_last_fix_unlocked()
                self.serial_status = "Đã tắt giả lập, đang kết nối USB..."
        self._port_change_event.set()
        self.broadcast()

    def _load_last_position(self) -> None:
        if not LAST_POS_PATH.exists():
            return
        try:
            data = json.loads(LAST_POS_PATH.read_text(encoding="utf-8"))
            lat = data.get("lat")
            lon = data.get("lon")
            if isinstance(lat, (int, float)) and isinstance(lon, (int, float)):
                if math.isfinite(lat) and math.isfinite(lon) and -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0:
                    if not (lat == 0 and lon == 0):
                        self.last_real_fix = data
                        with self.lock:
                            self._restore_from_last_fix_unlocked()
        except Exception:
            pass

    def _restore_from_last_fix_unlocked(self) -> None:
        if not self.last_real_fix:
            self.home = None
            self.telemetry = {}
            return
        saved = self.last_real_fix
        saved_home = saved.get("home")
        if (
            isinstance(saved_home, list)
            and len(saved_home) == 2
            and all(isinstance(v, (int, float)) and math.isfinite(v) for v in saved_home)
        ):
            self.home = [float(saved_home[0]), float(saved_home[1])]
        else:
            self.home = None
        hdg = saved.get("headingDeg")
        if isinstance(hdg, (int, float)) and math.isfinite(hdg):
            self.last_heading_deg = round(float(hdg), 1)
        self.telemetry = {
            "linkActive": False,
            "gpsValid": False,
            "gpsPosValid": False,
            "lat": float(saved["lat"]),
            "lon": float(saved["lon"]),
            "altM": saved.get("altM"),
            "gpsAltM": saved.get("gpsAltM"),
            "hAccM": saved.get("hAccM"),
            "sats": saved.get("sats", 0),
            "fixType": saved.get("fixType", 0),
            "headingDeg": self.last_heading_deg,
            "headingLive": False,
            "lastFixAt": saved.get("lastFixAt"),
            "lastFixDate": saved.get("savedDate"),
        }
        self._recompute_home_offset_unlocked()

    def _write_last_fix_to_disk(self, payload: dict) -> None:
        try:
            tmp_path = LAST_POS_PATH.with_suffix(".json.tmp")
            tmp_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
            os.replace(tmp_path, LAST_POS_PATH)
        except OSError:
            pass

    def flush_last_position(self) -> None:
        payload: dict | None = None
        with self.lock:
            if self._last_fix_dirty and self.last_real_fix is not None:
                payload = dict(self.last_real_fix)
                self._last_fix_dirty = False
                self._last_disk_save_mono = time.monotonic()
        if payload is not None:
            self._write_last_fix_to_disk(payload)

    def set_home_now(self) -> bool:
        with self.lock:
            lat = self.telemetry.get("lat")
            lon = self.telemetry.get("lon")
            if lat is None or lon is None:
                return False
            self.home = [lat, lon]
            self._recompute_home_offset_unlocked()
        self.broadcast()
        return True

    def clear_trace(self) -> None:
        with self.lock:
            self.trace.clear()
        self.broadcast()

    def set_my_location(self, lat: float | None, lon: float | None, acc_m: float | None) -> bool:
        if lat is None or lon is None:
            return False
        if not (math.isfinite(lat) and math.isfinite(lon) and -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            return False
        clean_acc = round(acc_m, 1) if (acc_m is not None and math.isfinite(acc_m) and acc_m >= 0) else None
        with self.lock:
            self.my_location = {
                "lat": round(lat, 7),
                "lon": round(lon, 7),
                "accM": clean_acc,
            }
        self.broadcast()
        return True

    def _recompute_home_offset_unlocked(self) -> None:
        lat = self.telemetry.get("lat")
        lon = self.telemetry.get("lon")
        if self.home is not None and lat is not None and lon is not None:
            ns, es = wgs84_scales(self.home[0])
            north_m = (lat - self.home[0]) * ns
            east_m = wrap_lon(lon - self.home[1]) * es
            self.telemetry["northM"] = round(north_m, 2)
            self.telemetry["eastM"] = round(east_m, 2)
            self.telemetry["distanceHomeM"] = round(math.hypot(north_m, east_m), 2)
        else:
            self.telemetry["northM"] = None
            self.telemetry["eastM"] = None
            self.telemetry["distanceHomeM"] = None

    def _append_trace_unlocked(self, lat: float, lon: float) -> None:
        if not self.trace:
            self.trace.append([round(lat, 7), round(lon, 7)])
            return
        prev_lat, prev_lon = self.trace[-1]
        ns, es = wgs84_scales(prev_lat)
        dist = math.hypot((lat - prev_lat) * ns, wrap_lon(lon - prev_lon) * es)
        if dist >= 0.25:
            self.trace.append([round(lat, 7), round(lon, 7)])

    def ingest_csv_row(self, row: dict[str, str]) -> None:
        now_mono = time.monotonic()
        gps_valid = parse_int(row.get("gps_valid")) == 1
        gps_pos_valid = parse_int(row.get("gps_pos_valid")) == 1
        lat_e7 = parse_int(row.get("gps_lat_e7"))
        lon_e7 = parse_int(row.get("gps_lon_e7"))
        fix_type = parse_int(row.get("gps_fix"))
        sats = parse_int(row.get("gps_sats"))

        lat: float | None = None
        lon: float | None = None
        if gps_pos_valid and -900000000 <= lat_e7 <= 900000000 and -1800000000 <= lon_e7 <= 1800000000:
            if not (lat_e7 == 0 and lon_e7 == 0):
                lat = lat_e7 / 1e7
                lon = lon_e7 / 1e7
            else:
                gps_pos_valid = False

        vn_ms = parse_int(row.get("gps_vn_cms")) / 100.0 if gps_valid else 0.0
        ve_ms = parse_int(row.get("gps_ve_cms")) / 100.0 if gps_valid else 0.0
        speed_ms = math.hypot(vn_ms, ve_ms)

        hdg_valid = parse_int(row.get("heading_valid")) == 1
        hdg_cd = parse_int(row.get("heading_cd"), -1)
        heading_deg: float | None = None
        if hdg_valid and 0 <= hdg_cd < 36000:
            heading_deg = hdg_cd / 100.0
        elif gps_valid and speed_ms > 0.6:
            heading_deg = (math.degrees(math.atan2(ve_ms, vn_ms)) + 360.0) % 360.0

        alt_valid = parse_int(row.get("alt_valid")) == 1
        alt_cm = parse_float(row.get("alt_cm"))
        alt_m = round(alt_cm / 100.0, 2) if (alt_valid and alt_cm is not None) else None

        gps_alt_cm = parse_float(row.get("gps_alt_cm"))
        gps_alt_m = round(gps_alt_cm / 100.0, 2) if gps_alt_cm is not None else None

        hacc_cm = parse_int(row.get("gps_hacc_cm"), -1)
        hacc_m = round(hacc_cm / 100.0, 2) if hacc_cm >= 0 else None

        bat_mv = parse_int(row.get("bat_mv"), -1)
        bat_v = round(bat_mv / 1000.0, 2) if bat_mv > 0 else None

        armed_raw = parse_int(row.get("armed"), -1)
        armed = (armed_raw == 1) if armed_raw >= 0 else None

        rc_pct = parse_int(row.get("rc_pct"), -1)
        down_pct = parse_int(row.get("down_pct"), -1)
        down_age_ms = parse_int(row.get("down_age_ms"), -1)
        link_active = (down_age_ms >= 0 and down_age_ms < 350)

        disk_payload_to_write: dict | None = None
        with self.lock:
            if self.demo_mode:
                return
            just_armed = (armed is True and self._was_armed is False)
            if armed is not None:
                self._was_armed = armed
            if heading_deg is not None:
                self.last_heading_deg = round(heading_deg, 1)
            self.rows_received += 1
            self.last_row_mono = now_mono

            if gps_pos_valid and lat is not None and lon is not None:
                self.valid_fix_streak += 1
                if just_armed:
                    # Re-latch launch Home on every new ARM takeoff (matching FC Option B)
                    self.home = [lat, lon]
                    self.trace.clear()
                elif self.home is None:
                    good_3d = (fix_type >= 3 and (hacc_m is None or hacc_m <= 15.0))
                    if good_3d or self.valid_fix_streak >= 5:
                        self.home = [lat, lon]
                self._append_trace_unlocked(lat, lon)

                now_time_str = time.strftime("%H:%M:%S")
                now_date_str = time.strftime("%Y-%m-%d %H:%M:%S")
                self.last_real_fix = {
                    "lat": round(lat, 7),
                    "lon": round(lon, 7),
                    "altM": alt_m,
                    "gpsAltM": gps_alt_m,
                    "hAccM": hacc_m,
                    "headingDeg": self.last_heading_deg,
                    "sats": sats,
                    "fixType": fix_type,
                    "home": self.home,
                    "lastFixAt": now_time_str,
                    "savedDate": now_date_str,
                }
                self._last_fix_dirty = True
                if (now_mono - self._last_disk_save_mono) >= 1.0:
                    disk_payload_to_write = dict(self.last_real_fix)
                    self._last_fix_dirty = False
                    self._last_disk_save_mono = now_mono
            else:
                self.valid_fix_streak = 0
                if self._last_fix_dirty and self.last_real_fix is not None:
                    disk_payload_to_write = dict(self.last_real_fix)
                    self._last_fix_dirty = False
                    self._last_disk_save_mono = now_mono

            # Keep last known lat/lon visible (marked stale) if GPS or RF link drops
            prev_lat = self.telemetry.get("lat")
            prev_lon = self.telemetry.get("lon")
            if prev_lat is None and self.last_real_fix is not None:
                prev_lat = self.last_real_fix["lat"]
                prev_lon = self.last_real_fix["lon"]
            cur_lat = lat if lat is not None else prev_lat
            cur_lon = lon if lon is not None else prev_lon
            last_fix_at = self.last_real_fix.get("lastFixAt") if self.last_real_fix else None
            last_fix_date = self.last_real_fix.get("savedDate") if self.last_real_fix else None

            self.telemetry = {
                "s3Ms": parse_int(row.get("s3_ms")),
                "fcMs": parse_int(row.get("fc_ui_ms")),
                "linkActive": link_active,
                "rcHz": parse_int(row.get("rc_hz")),
                "rcPct": rc_pct if rc_pct >= 0 else None,
                "downPct": down_pct if down_pct >= 0 else None,
                "downHz": parse_int(row.get("down_hz")),
                "paLevel": parse_int(row.get("pa")),
                "armed": armed,
                "sdState": parse_int(row.get("sd_state"), -1),
                "batV": bat_v,
                "altM": alt_m if alt_m is not None else (self.last_real_fix.get("altM") if (not gps_pos_valid and self.last_real_fix) else None),
                "gpsAltM": gps_alt_m if gps_alt_m is not None else (self.last_real_fix.get("gpsAltM") if (not gps_pos_valid and self.last_real_fix) else None),
                "gpsValid": gps_valid,
                "gpsPosValid": gps_pos_valid,
                "lat": cur_lat,
                "lon": cur_lon,
                "vnMs": round(vn_ms, 2),
                "veMs": round(ve_ms, 2),
                "speedMs": round(speed_ms, 2),
                "hAccM": hacc_m if hacc_m is not None else (self.last_real_fix.get("hAccM") if (not gps_pos_valid and self.last_real_fix) else None),
                "sats": sats,
                "fixType": fix_type,
                "gpsFlagsHex": row.get("gps_flags_hex", "0000"),
                "gpsAgeMs": parse_int(row.get("gps_age_ms"), -1),
                "gpsPosAgeMs": parse_int(row.get("gps_pos_age_ms"), -1),
                "gpsRxTotal": parse_int(row.get("gps_rx_total")),
                "headingDeg": self.last_heading_deg,
                "headingLive": hdg_valid,
                "lastFixAt": last_fix_at,
                "lastFixDate": last_fix_date,
            }
            self._recompute_home_offset_unlocked()
        if disk_payload_to_write is not None:
            self._write_last_fix_to_disk(disk_payload_to_write)
        self.broadcast()

    def step_demo(self, t: float) -> None:
        with self.lock:
            if not self.demo_mode:
                return
            if self.home is None:
                self.home = [DEMO_BASE_LAT, DEMO_BASE_LON]
            ns, es = wgs84_scales(self.home[0])
            radius_m = 28.0
            omega = 0.22  # rad/s (~28.5 s per lap)
            angle = t * omega
            north_m = radius_m * math.sin(angle)
            east_m = radius_m * (1.0 - math.cos(angle))
            vn_ms = radius_m * omega * math.cos(angle)
            ve_ms = radius_m * omega * math.sin(angle)
            speed_ms = math.hypot(vn_ms, ve_ms)
            heading_deg = (math.degrees(math.atan2(ve_ms, vn_ms)) + 360.0) % 360.0
            lat = self.home[0] + north_m / ns
            lon = wrap_lon(self.home[1] + east_m / es)
            self._append_trace_unlocked(lat, lon)
            self.rows_received += 1
            self.last_row_mono = time.monotonic()
            self.last_heading_deg = round(heading_deg, 1)
            self.telemetry = {
                "s3Ms": int(t * 1000) & 0xFFFFFFFF,
                "fcMs": int(t * 1000) & 0xFFFFFFFF,
                "linkActive": True,
                "rcHz": 200,
                "rcPct": 99,
                "downPct": 92,
                "downHz": 46,
                "paLevel": 1,
                "armed": True,
                "sdState": 2,
                "batV": round(11.65 - 0.05 * math.sin(t * 0.1), 2),
                "altM": round(8.5 + 1.5 * math.sin(t * 0.35), 2),
                "gpsAltM": round(22.5 + 1.5 * math.sin(t * 0.35), 2),
                "gpsValid": True,
                "gpsPosValid": True,
                "lat": lat,
                "lon": lon,
                "vnMs": round(vn_ms, 2),
                "veMs": round(ve_ms, 2),
                "speedMs": round(speed_ms, 2),
                "hAccM": 1.35,
                "sats": 16,
                "fixType": 3,
                "gpsFlagsHex": "3FFF",
                "gpsAgeMs": 45,
                "gpsPosAgeMs": 40,
                "gpsRxTotal": self.rows_received // 2,
                "headingDeg": self.last_heading_deg,
                "headingLive": True,
            }
            self._recompute_home_offset_unlocked()
        self.broadcast()

    def _build_state_unlocked(self) -> dict:
        now_mono = time.monotonic()
        stream_age = None if self.last_row_mono is None else round(max(0.0, now_mono - self.last_row_mono), 2)
        stream_fresh = stream_age is not None and stream_age < 1.5
        return {
            "serialConnected": self.serial_connected,
            "connectedPort": self.connected_port,
            "requestedPort": self.requested_port or "AUTO",
            "serialStatus": self.serial_status,
            "demoMode": self.demo_mode,
            "streamFresh": stream_fresh,
            "streamAgeS": stream_age,
            "rowsReceived": self.rows_received,
            "home": self.home,
            "myLocation": self.my_location,
            "trace": list(self.trace),
            "telemetry": self.telemetry,
            "lanUrls": [f"http://{ip}:{self.http_port}" for ip in get_lan_ips()],
        }

    def snapshot(self) -> dict:
        with self.lock:
            return self._build_state_unlocked()


def serial_worker(hub: TelemetryHub) -> None:
    demo_t0 = time.monotonic()
    while True:
        hub._port_change_event.clear()
        if hub.demo_mode:
            with hub.lock:
                hub.serial_connected = False
                hub.connected_port = None
            while hub.demo_mode and not hub._port_change_event.is_set():
                hub.step_demo(time.monotonic() - demo_t0)
                time.sleep(0.1)
            continue

        target_port = pick_auto_port(hub.requested_port)
        if not target_port or (hub.requested_port and target_port.upper() != hub.requested_port.upper()):
            with hub.lock:
                hub.serial_connected = False
                hub.connected_port = None
                if hub.requested_port:
                    hub.serial_status = f"Đang chờ cổng {hub.requested_port}..."
                else:
                    hub.serial_status = "Chưa thấy USB tay cầm — hãy cắm cáp USB..."
            hub.broadcast()
            hub._port_change_event.wait(1.5)
            continue

        ser: serial.Serial | None = None
        try:
            ser = serial.Serial()
            ser.port = target_port
            ser.baudrate = BAUD_RATE
            ser.timeout = 0.25
            ser.write_timeout = 0.25
            ser.dtr = True
            ser.rts = False
            ser.open()

            with hub.lock:
                hub.serial_connected = True
                hub.connected_port = target_port
                hub.serial_status = f"Đã mở {target_port} — chờ dòng dữ liệu..."
            hub.broadcast()

            headers: list[str] | None = None
            last_header_req = 0.0

            while not hub.demo_mode and not hub._port_change_event.is_set():
                now = time.monotonic()
                if headers is None and (now - last_header_req) >= 1.0:
                    try:
                        ser.write(b"?")
                    except serial.SerialException:
                        break
                    last_header_req = now

                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="ignore").strip()
                if not line:
                    continue

                if line.startswith("s3_ms,fc_ui_ms,"):
                    headers = line.split(",")
                    with hub.lock:
                        hub.serial_status = f"Đang nhận trực tiếp từ {target_port}"
                    hub.broadcast()
                    continue

                if headers is not None and line[0].isdigit():
                    parts = line.split(",")
                    if len(parts) == len(headers):
                        row_dict = dict(zip(headers, parts))
                        with hub.lock:
                            hub.serial_status = f"Đang nhận trực tiếp từ {target_port}"
                        hub.ingest_csv_row(row_dict)
                    elif len(parts) > 50:
                        # Header layout changed (e.g. controller rebooted); request fresh header
                        headers = None

        except (serial.SerialException, OSError) as exc:
            with hub.lock:
                hub.serial_connected = False
                hub.connected_port = None
                hub.serial_status = f"Mất kết nối {target_port} ({exc.__class__.__name__}) — đang thử lại..."
            hub.broadcast()
            hub._port_change_event.wait(1.5)
        finally:
            hub.flush_last_position()
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass


def make_handler(hub: TelemetryHub):
    class MapRequestHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt: str, *args) -> None:
            pass

        def _send_json(self, data: dict | list, status: int = 200) -> None:
            body = json.dumps(data, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self) -> dict:
            length = int(self.headers.get("Content-Length", "0") or "0")
            if length <= 0 or length > 65536:
                return {}
            raw = self.rfile.read(length)
            try:
                return json.loads(raw.decode("utf-8"))
            except Exception:
                return {}

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            if path in ("/", "/index.html"):
                try:
                    body = INDEX_PATH.read_bytes()
                except OSError:
                    self.send_error(HTTPStatus.INTERNAL_SERVER_ERROR, "Missing index.html")
                    return
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return

            if path == "/api/state":
                self._send_json(hub.snapshot())
                return

            if path == "/api/ports":
                self._send_json({
                    "ports": list_serial_ports(),
                    "connectedPort": hub.connected_port,
                    "requestedPort": hub.requested_port or "AUTO",
                    "demoMode": hub.demo_mode,
                })
                return

            if path == "/api/stream":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                self.send_header("Cache-Control", "no-cache, no-store")
                self.send_header("Connection", "keep-alive")
                self.send_header("X-Accel-Buffering", "no")
                self.end_headers()

                sub_q = hub.subscribe()
                try:
                    while True:
                        try:
                            payload = sub_q.get(timeout=10.0)
                            chunk = f"data: {payload}\n\n".encode("utf-8")
                        except queue.Empty:
                            chunk = b": keepalive\n\n"
                        self.wfile.write(chunk)
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                    pass
                finally:
                    hub.unsubscribe(sub_q)
                return

            self.send_error(HTTPStatus.NOT_FOUND, "Not found")

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            if path == "/api/port":
                data = self._read_json_body()
                hub.set_port(data.get("port"))
                self._send_json({"ok": True})
                return

            if path == "/api/demo":
                data = self._read_json_body()
                hub.set_demo(bool(data.get("enabled", True)))
                self._send_json({"ok": True, "demoMode": hub.demo_mode})
                return

            if path == "/api/set_home":
                ok = hub.set_home_now()
                self._send_json({"ok": ok})
                return

            if path == "/api/clear_trace":
                hub.clear_trace()
                self._send_json({"ok": True})
                return

            if path == "/api/my_location":
                data = self._read_json_body()
                lat = parse_float(str(data.get("lat", "")))
                lon = parse_float(str(data.get("lon", "")))
                acc = parse_float(str(data.get("accM", "")))
                ok = hub.set_my_location(lat, lon, acc)
                self._send_json({"ok": ok})
                return

            self.send_error(HTTPStatus.NOT_FOUND, "Not found")

    return MapRequestHandler


def server_already_running(port: int) -> bool:
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state", timeout=0.8) as resp:
            if resp.status == 200:
                data = json.loads(resp.read().decode("utf-8"))
                return "serialConnected" in data and "telemetry" in data
    except Exception:
        return False
    return False


def main() -> None:
    parser = argparse.ArgumentParser(description="Drone Live GPS Map Server")
    parser.add_argument("--port", default=None, help="COM port (e.g. COM9). Default: auto-detect ESP32-S3")
    parser.add_argument("--http-port", type=int, default=DEFAULT_HTTP_PORT, help="HTTP port (default: 8787)")
    parser.add_argument("--demo", action="store_true", help="Start directly in Demo Simulator mode")
    parser.add_argument("--open-browser", action="store_true", help="Open browser on startup")
    args = parser.parse_args()

    local_url = f"http://localhost:{args.http_port}"
    if server_already_running(args.http_port):
        print(f"Server ban do dang chay san tai {local_url}")
        if args.open_browser:
            webbrowser.open(local_url)
        return

    hub = TelemetryHub(initial_port=args.port, http_port=args.http_port)
    if args.demo:
        hub.set_demo(True)

    try:
        httpd = ThreadingHTTPServer(("0.0.0.0", args.http_port), make_handler(hub))
    except OSError as exc:
        print(f"[LOI] Khong mo duoc cong HTTP {args.http_port}: {exc}", file=sys.stderr)
        sys.exit(1)

    httpd.daemon_threads = True
    threading.Thread(target=serial_worker, args=(hub,), daemon=True).start()

    lan_ips = get_lan_ips()
    print("=" * 62)
    print("  DRONE LIVE MAP SERVER DANG CHAY")
    print("=" * 62)
    print(f"  -> Xem tren Laptop : {local_url}")
    if lan_ips:
        for ip in lan_ips:
            print(f"  -> Xem tren Dien thoai (cung Wi-Fi/Hotspot): http://{ip}:{args.http_port}")
    else:
        print("  -> Dien thoai: ket noi cung Wi-Fi voi Laptop roi xem muc 'Dien thoai' tren Web")
    print("-" * 62)
    print("  Giu cua so nay mo khi bay. Nhan Ctrl+C hoac dong cua so de tat.")
    print("=" * 62, flush=True)

    if args.open_browser:
        threading.Timer(0.4, lambda: webbrowser.open(local_url)).start()

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nDang tat server...")
    finally:
        httpd.server_close()


if __name__ == "__main__":
    main()
