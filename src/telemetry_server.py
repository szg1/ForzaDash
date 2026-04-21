#!/usr/bin/env python3
"""Simple Forza Motorsport 7 telemetry receiver + dashboard."""

from __future__ import annotations

import argparse
import copy
import math
import os
import socket
import struct
import threading
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Dict, List, Tuple

from flask import Flask, jsonify, render_template_string

GRAVITY = 9.80665  # m/s^2
WHEELS = ("front_left", "front_right", "rear_left", "rear_right")


@dataclass(frozen=True)
class FieldDef:
    name: str
    fmt: str


def wheel_fields(prefix: str, fmt: str = "f") -> List[FieldDef]:
    return [FieldDef(f"{prefix}_{wheel}", fmt) for wheel in WHEELS]


SLED_FIELD_DEFS: List[FieldDef] = [
    FieldDef("is_race_on", "i"),
    FieldDef("timestamp_ms", "I"),
    FieldDef("engine_max_rpm", "f"),
    FieldDef("engine_idle_rpm", "f"),
    FieldDef("current_engine_rpm", "f"),
    FieldDef("acceleration_x", "f"),
    FieldDef("acceleration_y", "f"),
    FieldDef("acceleration_z", "f"),
    FieldDef("velocity_x", "f"),
    FieldDef("velocity_y", "f"),
    FieldDef("velocity_z", "f"),
    FieldDef("angular_velocity_x", "f"),
    FieldDef("angular_velocity_y", "f"),
    FieldDef("angular_velocity_z", "f"),
    FieldDef("yaw", "f"),
    FieldDef("pitch", "f"),
    FieldDef("roll", "f"),
]

SLED_FIELD_DEFS += wheel_fields("suspension_travel_norm")
SLED_FIELD_DEFS += wheel_fields("tire_slip_ratio")
SLED_FIELD_DEFS += wheel_fields("wheel_rotation_speed")
SLED_FIELD_DEFS += wheel_fields("wheel_on_rumble_strip", "i")
SLED_FIELD_DEFS += wheel_fields("wheel_in_puddle_depth")
SLED_FIELD_DEFS += wheel_fields("surface_rumble")
SLED_FIELD_DEFS += wheel_fields("tire_slip_angle")
SLED_FIELD_DEFS += wheel_fields("tire_combined_slip")
SLED_FIELD_DEFS += wheel_fields("suspension_travel_meters")
SLED_FIELD_DEFS += [
    FieldDef("car_ordinal", "i"),
    FieldDef("car_class", "i"),
    FieldDef("car_performance_index", "i"),
    FieldDef("drivetrain_type", "i"),
    FieldDef("num_cylinders", "i"),
]

DASH_EXTRA_FIELDS: List[FieldDef] = [
    FieldDef("position_x", "f"),
    FieldDef("position_y", "f"),
    FieldDef("position_z", "f"),
    FieldDef("speed", "f"),
    FieldDef("power", "f"),
    FieldDef("torque", "f"),
]
DASH_EXTRA_FIELDS += wheel_fields("tire_temp")
DASH_EXTRA_FIELDS += [
    FieldDef("boost", "f"),
    FieldDef("fuel", "f"),
    FieldDef("distance_traveled", "f"),
    FieldDef("best_lap", "f"),
    FieldDef("last_lap", "f"),
    FieldDef("current_lap", "f"),
    FieldDef("current_race_time", "f"),
    FieldDef("lap_number", "H"),
    FieldDef("race_position", "B"),
    FieldDef("accel", "B"),
    FieldDef("brake", "B"),
    FieldDef("clutch", "B"),
    FieldDef("hand_brake", "B"),
    FieldDef("gear", "B"),
    FieldDef("steer", "b"),
    FieldDef("normalized_driving_line", "b"),
    FieldDef("normalized_ai_brake_difference", "b"),
]
DASH_EXTRA_FIELDS += wheel_fields("tire_wear")
DASH_EXTRA_FIELDS.append(FieldDef("track_ordinal", "i"))

DASH_FIELD_DEFS: List[FieldDef] = SLED_FIELD_DEFS + DASH_EXTRA_FIELDS

FORZA_SLED_STRUCT = struct.Struct("<" + "".join(field.fmt for field in SLED_FIELD_DEFS))
FORZA_DASH_STRUCT = struct.Struct("<" + "".join(field.fmt for field in DASH_FIELD_DEFS))

CAR_CLASS_LABELS = ["D", "C", "B", "A", "S", "R", "P", "X"]
DRIVETRAIN_LABELS = {0: "FWD", 1: "RWD", 2: "AWD"}


def car_class_label(value: int | None) -> str | None:
    if value is None:
        return None
    if 0 <= value < len(CAR_CLASS_LABELS):
        return CAR_CLASS_LABELS[value]
    return None


def drivetrain_label(value: int | None) -> str | None:
    if value is None:
        return None
    return DRIVETRAIN_LABELS.get(value)


def format_lap_time(seconds: float | None) -> str | None:
    if seconds is None or seconds <= 0:
        return None
    minutes = int(seconds // 60)
    remainder = seconds - minutes * 60
    return f"{minutes}:{remainder:06.3f}"


def lap_entry(value: float | None) -> Dict[str, Any] | None:
    if value is None:
        return None
    return {"seconds": value, "formatted": format_lap_time(value)}


def to_percent_from_byte(value: int | None) -> float | None:
    if value is None:
        return None
    return clamp(value / 255.0, 0.0, 1.0) * 100.0


def to_signed_percent_from_byte(value: int | None) -> float | None:
    if value is None:
        return None
    return clamp(value / 127.0, -1.0, 1.0) * 100.0

# Shared state for HTTP handlers.
class _LatestSample:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._data: Dict[str, Any] | None = None

    def set(self, data: Dict[str, Any]) -> None:
        with self._lock:
            self._data = data

    def get(self) -> Dict[str, Any] | None:
        with self._lock:
            return copy.deepcopy(self._data)


latest_sample = _LatestSample()
app = Flask(__name__)


def parse_forza_packet(payload: bytes) -> Dict[str, Any]:
    """Decode the Forza UDP packet (Sled or Dash) into a dict."""

    packet_format, struct_def, field_defs = select_packet_format(payload)
    values = struct_def.unpack_from(payload[: struct_def.size])

    data: Dict[str, Any] = {"packet_format": packet_format}
    for field, value in zip(field_defs, values):
        data[field.name] = value
    return data


def select_packet_format(payload: bytes) -> Tuple[str, struct.Struct, List[FieldDef]]:
    payload_len = len(payload)
    if payload_len >= FORZA_DASH_STRUCT.size:
        return "dash", FORZA_DASH_STRUCT, DASH_FIELD_DEFS
    if payload_len >= FORZA_SLED_STRUCT.size:
        return "sled", FORZA_SLED_STRUCT, SLED_FIELD_DEFS
    raise ValueError(
        f"Packet too small (need at least {FORZA_SLED_STRUCT.size} bytes, got {payload_len})"
    )


def clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


def build_summary(parsed: Dict[str, Any]) -> Dict[str, Any]:
    """Create human-friendly values for the HTTP API."""

    if "speed" in parsed:
        speed_mps = parsed["speed"]
    else:
        speed_mps = math.sqrt(
            parsed["velocity_x"] ** 2
            + parsed["velocity_y"] ** 2
            + parsed["velocity_z"] ** 2
        )
    g_vector = {
        "x": parsed["acceleration_x"] / GRAVITY,
        "y": parsed["acceleration_y"] / GRAVITY,
        "z": parsed["acceleration_z"] / GRAVITY,
    }
    g_total = math.sqrt(sum(component ** 2 for component in g_vector.values()))

    tires: Dict[str, Dict[str, float]] = {}
    for wheel in WHEELS:
        combined_slip = clamp(parsed[f"tire_combined_slip_{wheel}"], 0.0, 1.0)
        wear_fraction = parsed.get(f"tire_wear_{wheel}")
        if wear_fraction is not None:
            wear_fraction = clamp(wear_fraction, 0.0, 1.0)
        else:
            wear_fraction = combined_slip
        tires[wheel] = {
            "slip_ratio": parsed[f"tire_slip_ratio_{wheel}"],
            "combined_slip": parsed[f"tire_combined_slip_{wheel}"],
            "wear_percent": wear_fraction * 100.0,
            "surface_rumble": parsed[f"surface_rumble_{wheel}"],
            "suspension_travel_m": parsed[f"suspension_travel_meters_{wheel}"],
        }
        temp = parsed.get(f"tire_temp_{wheel}")
        if temp is not None:
            tires[wheel]["temperature_c"] = temp

    car_info = {
        "class_index": parsed.get("car_class"),
        "class_label": car_class_label(parsed.get("car_class")),
        "performance_index": parsed.get("car_performance_index"),
        "ordinal": parsed.get("car_ordinal"),
        "drivetrain": drivetrain_label(parsed.get("drivetrain_type")),
        "drivetrain_code": parsed.get("drivetrain_type"),
        "num_cylinders": parsed.get("num_cylinders"),
    }

    powertrain = {
        "gear": parsed.get("gear"),
        "boost": parsed.get("boost"),
        "power": parsed.get("power"),
        "torque": parsed.get("torque"),
        "fuel": parsed.get("fuel"),
    }
    if powertrain["fuel"] is not None:
        powertrain["fuel_percent"] = clamp(powertrain["fuel"], 0.0, 1.0) * 100.0

    inputs = {
        "throttle": to_percent_from_byte(parsed.get("accel")),
        "brake": to_percent_from_byte(parsed.get("brake")),
        "clutch": to_percent_from_byte(parsed.get("clutch")),
        "handbrake": to_percent_from_byte(parsed.get("hand_brake")),
        "steering": to_signed_percent_from_byte(parsed.get("steer")),
    }

    lap_times = {
        "current": lap_entry(parsed.get("current_lap")),
        "last": lap_entry(parsed.get("last_lap")),
        "best": lap_entry(parsed.get("best_lap")),
    }
    current_race_time = lap_entry(parsed.get("current_race_time"))
    distance_m = parsed.get("distance_traveled")
    laps = {
        "lap_number": parsed.get("lap_number"),
        "race_position": parsed.get("race_position"),
        "lap_times": lap_times,
        "current_race_time": current_race_time,
        "distance_m": distance_m,
        "distance_km": (distance_m / 1000.0) if distance_m is not None else None,
    }

    position = {
        "x": parsed.get("position_x"),
        "y": parsed.get("position_y"),
        "z": parsed.get("position_z"),
    }

    driving = {
        "driving_line": to_signed_percent_from_byte(parsed.get("normalized_driving_line")),
        "ai_brake_difference": to_signed_percent_from_byte(
            parsed.get("normalized_ai_brake_difference")
        ),
    }

    return {
        "is_race_on": bool(parsed["is_race_on"]),
        "timestamp_ms": parsed["timestamp_ms"],
        "packet_format": parsed.get("packet_format", "sled"),
        "speed": {
            "mps": speed_mps,
            "kph": speed_mps * 3.6,
            "mph": speed_mps * 2.23693629,
        },
        "g_force": {"total": g_total, **g_vector},
        "engine": {
            "current_rpm": parsed["current_engine_rpm"],
            "idle_rpm": parsed["engine_idle_rpm"],
            "max_rpm": parsed["engine_max_rpm"],
        },
        "tires": tires,
        "suspension_norm": {
            wheel: parsed[f"suspension_travel_norm_{wheel}"] for wheel in WHEELS
        },
        "car": car_info,
        "powertrain": powertrain,
        "inputs": inputs,
        "laps": laps,
        "position": position,
        "driving": driving,
    }


def telemetry_listener(udp_port: int) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", udp_port))
    print(f"Listening for Forza telemetry on UDP {udp_port}...")
    last_log = 0.0

    while True:
        payload, sender = sock.recvfrom(1024)
        try:
            parsed = parse_forza_packet(payload)
            summary = build_summary(parsed)
        except ValueError as exc:
            print(f"Ignoring malformed packet from {sender}: {exc}")
            continue

        latest_sample.set(
            {
                "received_at": datetime.now(timezone.utc).isoformat(),
                "sender": f"{sender[0]}:{sender[1]}",
                "summary": summary,
            }
        )
        now = time.time()
        if now - last_log >= 5:
            speed = summary["speed"]["kph"]
            rpm = summary["engine"]["current_rpm"]
            packet_fmt = summary.get("packet_format", "sled").upper()
            print(
                f"{packet_fmt} sample from {sender[0]}:{sender[1]} — speed {speed:.1f} km/h, RPM {rpm:.0f}, race_on={summary['is_race_on']}"
            )
            last_log = now


def create_app() -> Flask:
    return app


@app.get("/telemetry")
def telemetry_endpoint():
    snapshot = latest_sample.get()
    if snapshot is None:
        return jsonify({"status": "waiting", "message": "No packets received yet."}), 503
    return jsonify(snapshot)


@app.get("/")
def dashboard():
    return render_template_string(
        DASHBOARD_HTML,
    )


DASHBOARD_HTML = """
<!doctype html>
<html lang="en">
  <head>
    <meta charset="utf-8" />
    <meta name="viewport" content="width=device-width, initial-scale=1" />
    <title>Forza Telemetry</title>
    <style>
      :root {
        --bg: #030712;
        --panel: #111927;
        --panel-border: #1d2a3b;
        --text-muted: #94a3b8;
        --accent: #22d3ee;
        --accent-2: #f472b6;
      }
      * { box-sizing: border-box; }
body {
  margin: 0;
  font-family: "Segoe UI", "Helvetica Neue", Arial, sans-serif;
  background: radial-gradient(circle at top, #0b1222, var(--bg));
  color: #f8fafc;
  overflow-x: hidden;
}
      header.hero {
        display: flex;
        justify-content: space-between;
        align-items: center;
        padding: 1.5rem 2rem;
        background: rgba(17, 24, 39, 0.9);
        box-shadow: 0 4px 20px rgba(0, 0, 0, 0.4);
        border-bottom: 1px solid rgba(148, 163, 184, 0.1);
        max-width: 1500px;
        margin: 0 auto;
      }
      header.hero h1 { margin: 0 0 0.4rem 0; font-size: 1.8rem; }
      header.hero p { margin: 0; color: var(--text-muted); }
      .hero-meta { text-align: right; }
      .hero-status { font-size: 1rem; margin-bottom: 0.3rem; }
      .hero-sub { font-size: 0.85rem; color: var(--text-muted); }
      .packet-pill {
        display: inline-block;
        padding: 0.25rem 0.75rem;
        border-radius: 999px;
        background: rgba(34, 211, 238, 0.15);
        border: 1px solid rgba(34, 211, 238, 0.4);
        color: #7dd3fc;
        font-size: 0.8rem;
        text-transform: uppercase;
        letter-spacing: 0.08em;
        margin-bottom: 0.4rem;
      }
      .dashboard-grid {
        display: grid;
        grid-template-columns: repeat(auto-fit, minmax(280px, 1fr));
        gap: 1rem;
        padding: 1.25rem 1.5rem 2rem;
        max-width: 1500px;
        margin: 0 auto 2rem;
      }
      #overlayStack {
        position: fixed;
        top: 20px;
        right: 20px;
        width: 270px;
        display: flex;
        flex-direction: column;
        gap: 0.8rem;
        z-index: 120;
      }
      .overlay-card {
        background: rgba(3, 7, 18, 0.88);
        border: 1px solid rgba(148, 163, 184, 0.3);
        border-radius: 16px;
        padding: 0.95rem 1.1rem;
        box-shadow: 0 20px 45px rgba(0, 0, 0, 0.45);
      }
      .overlay-title {
        font-size: 0.85rem;
        text-transform: uppercase;
        letter-spacing: 0.14em;
        color: var(--text-muted);
        margin-bottom: 0.4rem;
      }
      .overlay-value {
        font-size: 1.8rem;
        font-weight: 700;
        margin-bottom: 0.3rem;
      }
      .overlay-subline {
        font-size: 0.8rem;
        color: var(--text-muted);
        text-transform: uppercase;
        letter-spacing: 0.08em;
        margin-top: 0.2rem;
      }
      .overlay-meter {
        display: grid;
        grid-template-columns: 70px 1fr 45px;
        align-items: center;
        gap: 0.4rem;
        margin-top: 0.45rem;
      }
      .overlay-meter span {
        font-size: 0.7rem;
        text-transform: uppercase;
        color: var(--text-muted);
        letter-spacing: 0.08em;
      }
      .overlay-meter-track {
        height: 6px;
        border-radius: 999px;
        background: #1f2937;
        position: relative;
        overflow: hidden;
      }
      .overlay-meter-fill {
        position: absolute;
        top: 0;
        bottom: 0;
        left: 0;
        width: 0%;
        border-radius: 999px;
        background: linear-gradient(90deg, #f472b6, #22d3ee);
        transition: width 0.3s ease;
      }
      .overlay-meter-value {
        font-size: 0.85rem;
        text-align: right;
      }
      .overlay-row {
        display: flex;
        justify-content: space-between;
        font-size: 0.9rem;
        margin-top: 0.25rem;
      }
      .overlay-row strong {
        font-weight: 600;
      }
      #overlay-tires {
        list-style: none;
        margin: 0.3rem 0 0;
        padding: 0;
        display: grid;
        grid-template-columns: repeat(2, minmax(0, 1fr));
        gap: 0.3rem;
      }
      #overlay-tires li {
        display: flex;
        justify-content: space-between;
        background: rgba(15, 23, 42, 0.55);
        border-radius: 10px;
        padding: 0.35rem 0.5rem;
        font-size: 0.85rem;
      }
      #overlay-tires li.warning strong {
        color: #f97316;
      }
      #overlay-tires li span {
        text-transform: uppercase;
        letter-spacing: 0.08em;
        font-size: 0.68rem;
        color: var(--text-muted);
      }
      .overlay-lap-row {
        display: flex;
        justify-content: space-between;
        align-items: center;
        margin-bottom: 0.25rem;
        font-size: 0.95rem;
      }
      .overlay-lap-row span {
        text-transform: uppercase;
        letter-spacing: 0.08em;
        color: var(--text-muted);
        font-size: 0.7rem;
      }
      .overlay-lap-row strong {
        font-size: 1rem;
      }
      .panel {
        background: var(--panel);
        border: 1px solid var(--panel-border);
        border-radius: 18px;
        padding: 1.25rem;
        box-shadow: 0 14px 40px rgba(5, 7, 18, 0.55);
        position: relative;
        overflow: hidden;
      }
      .panel h2 {
        margin-top: 0;
        font-size: 1.1rem;
        letter-spacing: 0.05em;
        text-transform: uppercase;
        color: #7dd3fc;
      }
      .span-2 { grid-column: span 2; }
      .gauge-shell {
        width: 210px;
        height: 210px;
        margin: 0 auto;
        position: relative;
      }
      .gauge-shell svg {
        width: 100%;
        height: 100%;
        transform: rotate(-90deg);
      }
      .gauge-bg {
        stroke: #1f2937;
        stroke-width: 10;
        fill: none;
      }
      .gauge-fill {
        stroke-width: 10;
        stroke-linecap: round;
        fill: none;
        stroke-dasharray: 339.292;
        stroke-dashoffset: 339.292;
        transition: stroke-dashoffset 0.4s ease;
      }
      #speed-gauge-fill { stroke: var(--accent); }
      #rpm-gauge-fill { stroke: var(--accent-2); }
      .gauge-value {
        position: absolute;
        top: 50%;
        left: 50%;
        transform: translate(-50%, -50%);
        text-align: center;
      }
      .gauge-number {
        font-size: 3rem;
        font-weight: 700;
      }
      .gauge-sub {
        text-transform: uppercase;
        letter-spacing: 0.2em;
        font-size: 0.75rem;
        color: var(--text-muted);
      }
      .gauge-sub.smaller {
        letter-spacing: normal;
        font-size: 0.75rem;
      }
      .stat-list {
        list-style: none;
        margin: 0;
        padding: 0;
        display: grid;
        grid-template-columns: repeat(2, minmax(0, 1fr));
        gap: 0.75rem;
      }
      .stat-list li {
        display: flex;
        flex-direction: column;
        font-size: 0.95rem;
      }
      .stat-list span {
        color: var(--text-muted);
        text-transform: uppercase;
        font-size: 0.7rem;
        letter-spacing: 0.1em;
      }
      .stat-list strong {
        font-size: 1.1rem;
        margin-top: 0.15rem;
      }
      table {
        width: 100%;
        border-collapse: collapse;
        font-size: 0.95rem;
      }
      th, td {
        padding: 0.5rem 0;
        border-bottom: 1px solid rgba(148, 163, 184, 0.12);
        text-align: left;
      }
      th {
        color: var(--text-muted);
        text-transform: uppercase;
        font-size: 0.75rem;
        letter-spacing: 0.12em;
        font-weight: normal;
      }
      tr.warning td { color: #fbbf24; }
      .inputs, .lap-grid, .stat-grid {
        display: grid;
        gap: 0.75rem;
      }
      .input-row {
        display: grid;
        grid-template-columns: 110px 1fr 60px;
        align-items: center;
        gap: 0.5rem;
      }
      .input-row span.label {
        color: var(--text-muted);
        font-size: 0.85rem;
        text-transform: uppercase;
        letter-spacing: 0.08em;
      }
      .input-meter {
        height: 10px;
        background: #1f2937;
        border-radius: 999px;
        overflow: hidden;
        position: relative;
      }
      .input-meter-fill {
        position: absolute;
        top: 0;
        left: 0;
        bottom: 0;
        width: 0%;
        background: linear-gradient(90deg, #0ea5e9, #22d3ee);
        border-radius: 999px;
        transition: width 0.3s ease;
      }
      .input-row span.value {
        font-weight: 600;
        font-size: 0.95rem;
        text-align: right;
      }
      .steer-row {
        grid-template-columns: 110px 1fr 60px;
      }
      .steer-meter {
        height: 18px;
        background: #1f2937;
        border-radius: 999px;
        position: relative;
        overflow: hidden;
      }
      .steer-meter::before {
        content: "";
        position: absolute;
        top: 0;
        bottom: 0;
        left: 50%;
        width: 2px;
        background: rgba(148, 163, 184, 0.3);
      }
      .steer-pointer {
        position: absolute;
        top: -4px;
        width: 6px;
        height: 26px;
        background: var(--accent-2);
        border-radius: 3px;
        left: 50%;
        transform: translateX(0);
        transition: transform 0.3s ease;
      }
      .lap-grid {
        grid-template-columns: repeat(auto-fit, minmax(120px, 1fr));
      }
      .lap-grid div {
        background: rgba(15, 23, 42, 0.5);
        border-radius: 12px;
        padding: 0.7rem;
        text-align: center;
      }
      .lap-grid h3 {
        margin: 0;
        font-size: 0.75rem;
        text-transform: uppercase;
        letter-spacing: 0.12em;
        color: var(--text-muted);
      }
      .lap-grid p {
        margin: 0.2rem 0 0;
        font-size: 1.2rem;
        font-weight: 600;
      }
      .lap-meta {
        display: grid;
        grid-template-columns: repeat(3, minmax(0, 1fr));
        gap: 0.75rem;
        margin-top: 1rem;
      }
      .lap-meta div {
        background: rgba(15, 23, 42, 0.5);
        border-radius: 12px;
        padding: 0.75rem;
        text-align: center;
      }
      .lap-meta span {
        display: block;
        font-size: 0.75rem;
        color: var(--text-muted);
        text-transform: uppercase;
        letter-spacing: 0.08em;
      }
      .lap-meta strong {
        font-size: 1.4rem;
      }
      .car-panel {
        display: flex;
        flex-direction: column;
        align-items: center;
        gap: 1rem;
      }
      .car-shell {
        width: 220px;
        height: 400px;
        background: linear-gradient(180deg, #131e33, #09101f);
        border-radius: 130px / 70px;
        border: 3px solid rgba(148, 163, 184, 0.2);
        position: relative;
        box-shadow: inset 0 0 20px rgba(0, 0, 0, 0.7);
      }
      .car-shell::after {
        content: "";
        position: absolute;
        top: 20%;
        left: 15%;
        right: 15%;
        height: 30%;
        border-radius: 60px / 30px;
        background: radial-gradient(circle at 50% 20%, rgba(148, 163, 184, 0.4), rgba(15, 23, 42, 0.5));
      }
      .wheel {
        position: absolute;
        width: 60px;
        height: 100px;
        background: #0b1220;
        border-radius: 26px;
        border: 3px solid rgba(226, 232, 240, 0.2);
        display: flex;
        flex-direction: column;
        justify-content: center;
        align-items: center;
        gap: 0.2rem;
        font-size: 0.9rem;
        text-align: center;
        transition: border-color 0.3s ease, box-shadow 0.3s ease;
      }
      .wheel.fl { top: 10px; left: -35px; }
      .wheel.fr { top: 10px; right: -35px; }
      .wheel.rl { bottom: 10px; left: -35px; }
      .wheel.rr { bottom: 10px; right: -35px; }
      .wheel .wheel-label {
        font-size: 0.85rem;
        color: var(--text-muted);
        letter-spacing: 0.08em;
      }
      .wheel strong {
        font-size: 1rem;
      }
      .wheel .wheel-sub {
        font-size: 0.75rem;
        color: var(--text-muted);
      }
      .wheel.warning {
        border-color: #f97316;
        box-shadow: 0 0 18px rgba(249, 115, 22, 0.5);
      }
      .stat-grid {
        grid-template-columns: repeat(auto-fit, minmax(120px, 1fr));
      }
      .stat-grid div {
        background: rgba(15, 23, 42, 0.6);
        border-radius: 12px;
        padding: 0.75rem;
        text-align: center;
      }
      .stat-grid span {
        display: block;
        font-size: 0.75rem;
        text-transform: uppercase;
        letter-spacing: 0.08em;
        color: var(--text-muted);
      }
      .stat-grid strong {
        font-size: 1.2rem;
      }
      @media (max-width: 1024px) {
        #overlayStack {
          position: static;
          width: auto;
          margin: 1rem;
          flex-direction: row;
          flex-wrap: wrap;
        }
        .overlay-card {
          flex: 1 1 220px;
        }
      }
      @media (max-width: 768px) {
        header.hero { flex-direction: column; text-align: center; gap: 0.6rem; }
        .hero-meta { text-align: center; }
        .span-2 { grid-column: span 1; }
        .car-shell { transform: scale(0.85); }
        #overlayStack {
          margin: 1rem;
        }
      }
    </style>
  </head>
  <body>
    <div id="overlayStack">
      <div class="overlay-card">
        <div class="overlay-title">Live Speed</div>
        <div class="overlay-value" id="overlay-speed">-- km/h</div>
        <div class="overlay-subline">RPM <span id="overlay-rpm">--</span></div>
        <div class="overlay-subline">Gear <span id="overlay-gear">--</span> · Packet <span id="overlay-packet">--</span></div>
      </div>
      <div class="overlay-card">
        <div class="overlay-title">Driver Inputs</div>
        <div class="overlay-meter">
          <span>Throttle</span>
          <div class="overlay-meter-track"><div class="overlay-meter-fill" id="overlay-throttle"></div></div>
          <div class="overlay-meter-value" id="overlay-throttle-text">--%</div>
        </div>
        <div class="overlay-meter">
          <span>Brake</span>
          <div class="overlay-meter-track"><div class="overlay-meter-fill" id="overlay-brake"></div></div>
          <div class="overlay-meter-value" id="overlay-brake-text">--%</div>
        </div>
        <div class="overlay-meter">
          <span>Clutch</span>
          <div class="overlay-meter-track"><div class="overlay-meter-fill" id="overlay-clutch"></div></div>
          <div class="overlay-meter-value" id="overlay-clutch-text">--%</div>
        </div>
        <div class="overlay-meter">
          <span>Handbrake</span>
          <div class="overlay-meter-track"><div class="overlay-meter-fill" id="overlay-handbrake"></div></div>
          <div class="overlay-meter-value" id="overlay-handbrake-text">--%</div>
        </div>
        <div class="overlay-row">
          <span>Steer</span>
          <strong id="overlay-steer">--%</strong>
        </div>
      </div>
      <div class="overlay-card">
        <div class="overlay-title">Performance</div>
        <div class="overlay-row"><span>G Total</span><strong id="overlay-g-total">--</strong></div>
        <div class="overlay-row"><span>Boost</span><strong id="overlay-boost">--</strong></div>
        <div class="overlay-row"><span>Fuel</span><strong id="overlay-fuel">--</strong></div>
      </div>
      <div class="overlay-card" id="overlay-tire-card">
        <div class="overlay-title">Tire Wear</div>
        <ul id="overlay-tires"></ul>
      </div>
      <div class="overlay-card" id="lapOverlay">
        <div class="overlay-title">Lap Times</div>
        <div class="overlay-lap-row"><span>Current</span><strong id="lap-overlay-current">--:--.---</strong></div>
        <div class="overlay-lap-row"><span>Last</span><strong id="lap-overlay-last">--:--.---</strong></div>
        <div class="overlay-lap-row"><span>Best</span><strong id="lap-overlay-best">--:--.---</strong></div>
      </div>
    </div>
    <div class="layout-shell">
      <header class="hero">
        <div>
          <h1>Forza Motorsport 7 Telemetry</h1>
          <p>Live view of Forza Data Out (Sled &amp; Car Dash)</p>
        </div>
        <div class="hero-meta">
          <div class="packet-pill" id="packet-pill">--</div>
          <div class="hero-status" id="status">Waiting for telemetry...</div>
          <div class="hero-sub">Last packet: <span id="last-update">never</span></div>
        </div>
      </header>
    <main class="dashboard-grid">
      <section class="panel span-2">
        <h2>Speed</h2>
        <div class="gauge-shell">
          <svg viewBox="0 0 120 120">
            <circle class="gauge-bg" cx="60" cy="60" r="54"></circle>
            <circle class="gauge-fill" id="speed-gauge-fill" cx="60" cy="60" r="54"></circle>
          </svg>
          <div class="gauge-value">
            <div class="gauge-number" id="speed-value">--</div>
            <div class="gauge-sub">km/h</div>
            <div class="gauge-sub smaller">mph <span id="speed-mph">--</span> · mps <span id="speed-mps">--</span></div>
          </div>
        </div>
      </section>
      <section class="panel">
        <h2>RPM</h2>
        <div class="gauge-shell">
          <svg viewBox="0 0 120 120">
            <circle class="gauge-bg" cx="60" cy="60" r="54"></circle>
            <circle class="gauge-fill" id="rpm-gauge-fill" cx="60" cy="60" r="54"></circle>
          </svg>
          <div class="gauge-value">
            <div class="gauge-number" id="engine-current">--</div>
            <div class="gauge-sub">rpm</div>
            <div class="gauge-sub smaller">Idle <span id="engine-idle">--</span> · Max <span id="engine-max">--</span></div>
          </div>
        </div>
      </section>
      <section class="panel">
        <h2>G-Forces</h2>
        <div class="stat-grid">
          <div><span>Total</span><strong id="g-total">--</strong></div>
          <div><span>X</span><strong id="g-x">--</strong></div>
          <div><span>Y</span><strong id="g-y">--</strong></div>
          <div><span>Z</span><strong id="g-z">--</strong></div>
        </div>
      </section>
      <section class="panel">
        <h2>Car Details</h2>
        <ul class="stat-list">
          <li><span>Class</span><strong id="car-class">--</strong></li>
          <li><span>Performance Index</span><strong id="car-pi">--</strong></li>
          <li><span>Drivetrain</span><strong id="car-drivetrain">--</strong></li>
          <li><span>Gear</span><strong id="car-gear">--</strong></li>
          <li><span>Cylinders</span><strong id="car-cylinders">--</strong></li>
          <li><span>Car Ordinal</span><strong id="car-ordinal">--</strong></li>
        </ul>
      </section>
      <section class="panel span-2 car-panel">
        <h2>Tire Map</h2>
        <div class="car-shell">
          <div class="wheel fl" id="wheel-front_left">
            <div class="wheel-label">FL</div>
            <strong id="wheel-front_left-wear">--%</strong>
            <div class="wheel-sub">Temp <span id="wheel-front_left-temp">--</span></div>
            <div class="wheel-sub">Slip <span id="wheel-front_left-slip">--</span></div>
          </div>
          <div class="wheel fr" id="wheel-front_right">
            <div class="wheel-label">FR</div>
            <strong id="wheel-front_right-wear">--%</strong>
            <div class="wheel-sub">Temp <span id="wheel-front_right-temp">--</span></div>
            <div class="wheel-sub">Slip <span id="wheel-front_right-slip">--</span></div>
          </div>
          <div class="wheel rl" id="wheel-rear_left">
            <div class="wheel-label">RL</div>
            <strong id="wheel-rear_left-wear">--%</strong>
            <div class="wheel-sub">Temp <span id="wheel-rear_left-temp">--</span></div>
            <div class="wheel-sub">Slip <span id="wheel-rear_left-slip">--</span></div>
          </div>
          <div class="wheel rr" id="wheel-rear_right">
            <div class="wheel-label">RR</div>
            <strong id="wheel-rear_right-wear">--%</strong>
            <div class="wheel-sub">Temp <span id="wheel-rear_right-temp">--</span></div>
            <div class="wheel-sub">Slip <span id="wheel-rear_right-slip">--</span></div>
          </div>
        </div>
      </section>
      <section class="panel span-2">
        <h2>Tire Details</h2>
        <table>
          <thead>
            <tr>
              <th>Wheel</th>
              <th>Wear %</th>
              <th>Slip</th>
              <th>Temp °C</th>
              <th>Surface</th>
            </tr>
          </thead>
          <tbody id="tires-body"></tbody>
        </table>
      </section>
      <section class="panel">
        <h2>Driver Inputs</h2>
        <div class="inputs">
          <div class="input-row">
            <span class="label">Throttle</span>
            <div class="input-meter"><div class="input-meter-fill" id="throttle-fill"></div></div>
            <span class="value" id="throttle-value">--%</span>
          </div>
          <div class="input-row">
            <span class="label">Brake</span>
            <div class="input-meter"><div class="input-meter-fill" id="brake-fill"></div></div>
            <span class="value" id="brake-value">--%</span>
          </div>
          <div class="input-row">
            <span class="label">Clutch</span>
            <div class="input-meter"><div class="input-meter-fill" id="clutch-fill"></div></div>
            <span class="value" id="clutch-value">--%</span>
          </div>
          <div class="input-row">
            <span class="label">Handbrake</span>
            <div class="input-meter"><div class="input-meter-fill" id="handbrake-fill"></div></div>
            <span class="value" id="handbrake-value">--%</span>
          </div>
          <div class="input-row steer-row">
            <span class="label">Steer</span>
            <div class="steer-meter"><div class="steer-pointer" id="steer-pointer"></div></div>
            <span class="value" id="steer-value">--%</span>
          </div>
        </div>
      </section>
      <section class="panel">
        <h2>Powertrain</h2>
        <div class="stat-grid">
          <div><span>Power</span><strong id="power-value">--</strong></div>
          <div><span>Torque</span><strong id="torque-value">--</strong></div>
          <div><span>Boost</span><strong id="boost-value">--</strong></div>
          <div><span>Fuel</span><strong id="fuel-value">--</strong></div>
        </div>
      </section>
      <section class="panel">
        <h2>Race &amp; Lap</h2>
        <div class="lap-grid">
          <div>
            <h3>Current</h3>
            <p id="lap-current">--:--.--- </p>
          </div>
          <div>
            <h3>Last</h3>
            <p id="lap-last">--:--.---</p>
          </div>
          <div>
            <h3>Best</h3>
            <p id="lap-best">--:--.---</p>
          </div>
        </div>
        <div class="lap-meta">
          <div><span>Lap</span><strong id="lap-number">--</strong></div>
          <div><span>Position</span><strong id="race-position">--</strong></div>
          <div><span>Race Time</span><strong id="race-time">--</strong></div>
        </div>
      </section>
      <section class="panel">
        <h2>Track Position</h2>
        <div class="stat-grid">
          <div><span>X</span><strong id="position-x">--</strong></div>
          <div><span>Y</span><strong id="position-y">--</strong></div>
          <div><span>Z</span><strong id="position-z">--</strong></div>
          <div><span>Distance</span><strong id="race-distance">--</strong></div>
        </div>
      </section>
      <section class="panel">
        <h2>Suspension (Normalized)</h2>
        <div class="stat-grid">
          <div><span>Front Left</span><strong id="susp-fl">--</strong></div>
          <div><span>Front Right</span><strong id="susp-fr">--</strong></div>
          <div><span>Rear Left</span><strong id="susp-rl">--</strong></div>
          <div><span>Rear Right</span><strong id="susp-rr">--</strong></div>
        </div>
      </section>
      <section class="panel">
        <h2>Driving Aids</h2>
        <div class="stat-grid">
          <div><span>Driving Line</span><strong id="driving-line">--</strong></div>
          <div><span>AI Brake Diff</span><strong id="ai-brake-diff">--</strong></div>
        </div>
      </section>
    </main>
    <script>
      const GAUGE_CIRC = 339.292;
      function setGaugeFill(id, ratio) {
        const el = document.getElementById(id);
        if (!el) return;
        const clamped = Math.max(0, Math.min(1, ratio || 0));
        el.style.strokeDashoffset = GAUGE_CIRC * (1 - clamped);
      }
      function setBarWidth(id, percent) {
        const el = document.getElementById(id);
        if (!el) return;
        const value = Math.max(0, Math.min(100, percent || 0));
        el.style.width = value + "%";
      }
      function setText(id, value) {
        const el = document.getElementById(id);
        if (!el) return;
        el.textContent = value ?? "--";
      }
      function formatNumber(value, digits = 1) {
        return Number.isFinite(value) ? value.toFixed(digits) : "--";
      }
      function updateWheel(wheel, info) {
        const wear = typeof info.wear_percent === "number" ? info.wear_percent : null;
        const slip = typeof info.slip_ratio === "number" ? info.slip_ratio : null;
        const temp = typeof info.temperature_c === "number" ? info.temperature_c : null;
        setText(`wheel-${wheel}-wear`, wear != null ? wear.toFixed(0) + "%" : "--%");
        setText(`wheel-${wheel}-temp`, temp != null ? temp.toFixed(0) : "--");
        setText(`wheel-${wheel}-slip`, slip != null ? slip.toFixed(2) : "--");
        const block = document.getElementById(`wheel-${wheel}`);
        if (block && wear != null) {
          block.classList.toggle("warning", wear > 80);
          const color = wear < 60 ? "#10b981" : wear < 80 ? "#fbbf24" : "#f87171";
          block.style.borderColor = color;
          block.style.boxShadow = `0 0 18px ${color}55`;
        }
      }
      function setLapDisplay(id, lap) {
        if (!lap || !lap.formatted) {
          setText(id, "--:--.---");
          return;
        }
        setText(id, lap.formatted);
      }
      function setSteering(value) {
        const display = document.getElementById("steer-value");
        const pointer = document.getElementById("steer-pointer");
        if (display) {
          display.textContent = Number.isFinite(value) ? value.toFixed(0) + "%" : "--%";
        }
        if (pointer) {
          const clamped = Math.max(-100, Math.min(100, value || 0));
          pointer.style.transform = `translateX(${clamped / 2}%)`;
        }
      }
      function setOverlayMeter(fillId, textId, percent) {
        const fill = document.getElementById(fillId);
        const text = document.getElementById(textId);
        const clamped = percent == null ? null : Math.max(0, Math.min(100, percent));
        if (fill) {
          fill.style.width = clamped == null ? "0%" : clamped + "%";
        }
        if (text) {
          text.textContent = clamped != null ? clamped.toFixed(0) + "%" : "--%";
        }
      }
      function updateOverlayTires(tires) {
        const list = document.getElementById("overlay-tires");
        if (!list) return;
        list.innerHTML = "";
        Object.entries(tires).forEach(([wheel, info]) => {
          const wear = typeof info.wear_percent === "number" ? info.wear_percent : null;
          const li = document.createElement("li");
          li.className = wear != null && wear > 80 ? "warning" : "";
          const label = wheel.replace("_", " ");
          li.innerHTML = `<span>${label}</span><strong>${wear != null ? wear.toFixed(0) + "%" : "--%"}</strong>`;
          list.appendChild(li);
        });
      }
      async function refreshTelemetry() {
        try {
          const response = await fetch("/telemetry");
          if (!response.ok) {
            const text = await response.text();
            document.getElementById("status").textContent = text;
            return;
          }
          const data = await response.json();
          const summary = data.summary;
          const packetLabel = summary.packet_format ? summary.packet_format.toUpperCase() : "SLED";
          document.getElementById("status").textContent = `Sender ${data.sender} · ${packetLabel}`;
          const packetPill = document.getElementById("packet-pill");
          if (packetPill) packetPill.textContent = packetLabel;
          setText("overlay-packet", packetLabel);
          const last = document.getElementById("last-update");
          if (last) {
            const ts = new Date(data.received_at);
            last.textContent = isNaN(ts) ? data.received_at : ts.toLocaleTimeString();
          }

          const speed = summary.speed;
          setGaugeFill("speed-gauge-fill", Math.min(speed.kph / 400, 1));
          setText("speed-value", speed.kph.toFixed(1));
          setText("speed-mph", speed.mph.toFixed(1));
          setText("speed-mps", speed.mps.toFixed(1));
          setText("overlay-speed", `${speed.kph.toFixed(1)} km/h`);

          const g = summary.g_force;
          setText("g-total", g.total.toFixed(2));
          setText("g-x", g.x.toFixed(2));
          setText("g-y", g.y.toFixed(2));
          setText("g-z", g.z.toFixed(2));
          setText("overlay-g-total", g.total.toFixed(2));

          const engine = summary.engine;
          const rpmRatio = engine.max_rpm ? engine.current_rpm / engine.max_rpm : 0;
          setGaugeFill("rpm-gauge-fill", Math.max(0, Math.min(1, rpmRatio)));
          setText("engine-current", engine.current_rpm.toFixed(0));
          setText("engine-idle", engine.idle_rpm.toFixed(0));
          setText("engine-max", engine.max_rpm.toFixed(0));
          setText("overlay-rpm", engine.current_rpm.toFixed(0));

          const powertrain = summary.powertrain || {};
          setText("overlay-gear", powertrain.gear ?? "--");

          const tiresBody = document.getElementById("tires-body");
          tiresBody.innerHTML = "";
          Object.entries(summary.tires).forEach(([wheel, info]) => {
            updateWheel(wheel, info);
            const row = document.createElement("tr");
            const wear = typeof info.wear_percent === "number" ? info.wear_percent : 0;
            const temp = typeof info.temperature_c === "number" ? info.temperature_c.toFixed(1) : "--";
            row.innerHTML =
              `<td>${wheel.replace("_", " ")}</td>` +
              `<td>${wear.toFixed(1)}</td>` +
              `<td>${info.slip_ratio.toFixed(2)}</td>` +
              `<td>${temp}</td>` +
              `<td>${info.surface_rumble.toFixed(2)}</td>`;
            if (wear > 80) row.classList.add("warning");
            tiresBody.appendChild(row);
          });
          updateOverlayTires(summary.tires);

          const susp = summary.suspension_norm;
          setText("susp-fl", susp.front_left.toFixed(3));
          setText("susp-fr", susp.front_right.toFixed(3));
          setText("susp-rl", susp.rear_left.toFixed(3));
          setText("susp-rr", susp.rear_right.toFixed(3));

          const car = summary.car || {};
          setText("car-class", car.class_label ?? (car.class_index != null ? `Class ${car.class_index}` : "--"));
          setText("car-pi", car.performance_index ?? "--");
          setText("car-drivetrain", car.drivetrain ?? "--");
          setText("car-gear", powertrain.gear ?? "--");
          setText("car-cylinders", car.num_cylinders ?? "--");
          setText("car-ordinal", car.ordinal ?? "--");

          setText("power-value", formatNumber(powertrain.power, 0));
          setText("torque-value", formatNumber(powertrain.torque, 0));
          setText("boost-value", formatNumber(powertrain.boost, 1));
          const fuelPercent = powertrain.fuel_percent;
          setText("fuel-value", fuelPercent != null ? fuelPercent.toFixed(0) + "%" : "--");
          setText("overlay-boost", powertrain.boost != null ? powertrain.boost.toFixed(1) : "--");
          setText("overlay-fuel", fuelPercent != null ? fuelPercent.toFixed(0) + "%" : "--");

          const inputs = summary.inputs || {};
          setBarWidth("throttle-fill", inputs.throttle);
          setBarWidth("brake-fill", inputs.brake);
          setBarWidth("clutch-fill", inputs.clutch);
          setBarWidth("handbrake-fill", inputs.handbrake);
          setText("throttle-value", inputs.throttle != null ? inputs.throttle.toFixed(0) + "%" : "--%");
          setText("brake-value", inputs.brake != null ? inputs.brake.toFixed(0) + "%" : "--%");
          setText("clutch-value", inputs.clutch != null ? inputs.clutch.toFixed(0) + "%" : "--%");
          setText("handbrake-value", inputs.handbrake != null ? inputs.handbrake.toFixed(0) + "%" : "--%");
          setSteering(inputs.steering);
          setOverlayMeter("overlay-throttle", "overlay-throttle-text", inputs.throttle);
          setOverlayMeter("overlay-brake", "overlay-brake-text", inputs.brake);
          setOverlayMeter("overlay-clutch", "overlay-clutch-text", inputs.clutch);
          setOverlayMeter("overlay-handbrake", "overlay-handbrake-text", inputs.handbrake);
          setText("overlay-steer", inputs.steering != null ? inputs.steering.toFixed(0) + "%" : "--%");

          const laps = summary.laps || {};
          setLapDisplay("lap-current", laps.lap_times?.current);
          setLapDisplay("lap-last", laps.lap_times?.last);
          setLapDisplay("lap-best", laps.lap_times?.best);
          setLapDisplay("lap-overlay-current", laps.lap_times?.current);
          setLapDisplay("lap-overlay-last", laps.lap_times?.last);
          setLapDisplay("lap-overlay-best", laps.lap_times?.best);
          setText("lap-number", laps.lap_number ?? "--");
          setText("race-position", laps.race_position ?? "--");
          const raceTime = laps.current_race_time;
          setText("race-time", raceTime && raceTime.formatted ? raceTime.formatted : "--:--.---");
          const distanceDisplay =
            laps.distance_km != null ? `${laps.distance_km.toFixed(2)} km` : (laps.distance_m != null ? `${laps.distance_m.toFixed(0)} m` : "--");
          setText("race-distance", distanceDisplay);

          const position = summary.position || {};
          setText("position-x", formatNumber(position.x, 1));
          setText("position-y", formatNumber(position.y, 1));
          setText("position-z", formatNumber(position.z, 1));

          const driving = summary.driving || {};
          setText("driving-line", driving.driving_line != null ? driving.driving_line.toFixed(0) + "%" : "--");
          setText("ai-brake-diff", driving.ai_brake_difference != null ? driving.ai_brake_difference.toFixed(0) + "%" : "--");
        } catch (err) {
          document.getElementById("status").textContent = "Error fetching telemetry";
          console.error(err);
        }
      }
      setInterval(refreshTelemetry, 500);
      refreshTelemetry();
    </script>
  </body>
</html>
"""


def run_server(host: str, port: int, udp_port: int) -> None:
    listener_thread = threading.Thread(target=telemetry_listener, args=(udp_port,), daemon=True)
    listener_thread.start()

    print(f"HTTP dashboard available on http://{host}:{port}")
    app.run(host=host, port=port)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Forza Motorsport 7 telemetry dashboard")
    parser.add_argument("--host", default=os.environ.get("FORZA_HTTP_HOST", "0.0.0.0"))
    parser.add_argument("--port", type=int, default=int(os.environ.get("FORZA_HTTP_PORT", 8000)))
    parser.add_argument("--udp-port", type=int, default=int(os.environ.get("FORZA_UDP_PORT", 5606)))
    args = parser.parse_args()

    run_server(args.host, args.port, args.udp_port)
