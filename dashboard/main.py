"""FastAPI entry point for the local Smart Trolley control station.

Run from the repository root: ``python dashboard/main.py``.
"""
from __future__ import annotations

import asyncio
import copy
from collections import deque
from contextlib import asynccontextmanager
from datetime import datetime
import json
import math
import logging
import os
from pathlib import Path
import socket
import sys
import threading
import time
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
import uvicorn

ROOT = Path(__file__).resolve().parents[1]
if __package__ in (None, "") and str(ROOT) not in sys.path:
    # Direct script execution puts dashboard/ (not the repository root) on
    # sys.path.  Route previews load the shared C++ binding through the sibling
    # simulator package, so make the documented `python dashboard/main.py`
    # launch mode resolve repository packages exactly like `python -m` does.
    sys.path.insert(0, str(ROOT))

try:  # Supports both `python dashboard/main.py` and `python -m dashboard.main`.
    from .models import (ValidationError, build_visibility_edges, fit_nodes_to_room, plan_route, plan_motion_route, map_signature, native_planner_lock,
                         validate_graph, validate_map, validate_motion, validate_pid_gains,
                         validate_scene)
    from .serial_bridge import PROTOCOL_VERSION, SerialBridge, available_ports
    from .mqtt_bridge import MqttBridge
except ImportError:  # pragma: no cover - direct-script invocation
    from models import (ValidationError, build_visibility_edges, fit_nodes_to_room, plan_route, plan_motion_route, map_signature, native_planner_lock,
                        validate_graph, validate_map, validate_motion, validate_pid_gains,
                        validate_scene)
    from serial_bridge import PROTOCOL_VERSION, SerialBridge, available_ports
    from mqtt_bridge import MqttBridge

try:
    from amqtt.broker import Broker
except ImportError:  # pragma: no cover - lifespan reports the missing dependency
    Broker = None

CONFIG = ROOT / "config"
RUNTIME_SCENE = CONFIG / "dashboard_scene.json"
LOGS = ROOT / "logs"
LOGS.mkdir(exist_ok=True)
logging.basicConfig(filename=LOGS / "dashboard.log", level=logging.INFO,
                    format="%(asctime)s %(levelname)s %(message)s")

MQTT_BROKER_HOST = os.environ.get("TROLLEY_MQTT_HOST", "127.0.0.1")
MQTT_BROKER_PORT = int(os.environ.get("TROLLEY_MQTT_PORT", "1883"))
MQTT_BROKER_USERNAME = os.environ.get("TROLLEY_MQTT_USERNAME", "")
MQTT_BROKER_PASSWORD = os.environ.get("TROLLEY_MQTT_PASSWORD", "")
MQTT_BROKER_TLS = os.environ.get("TROLLEY_MQTT_TLS", "0") == "1"
MQTT_LOCAL_BROKER = MQTT_BROKER_HOST in {"127.0.0.1", "localhost", "::1"} and not MQTT_BROKER_TLS
REMOTE_DASHBOARD = os.environ.get("TROLLEY_REMOTE_DASHBOARD", "0") == "1"
DEFAULT_MODE = os.environ.get("TROLLEY_DEFAULT_MODE", "simulation")
if DEFAULT_MODE not in {"simulation", "hardware"}:
    raise RuntimeError("TROLLEY_DEFAULT_MODE must be simulation or hardware")
_lan_cache: tuple[float, list[str]] = (0.0, [])


def lan_addresses() -> list[str]:
    """Return usable local IPv4 addresses without requiring internet access."""
    global _lan_cache
    now = time.monotonic()
    if now - _lan_cache[0] < 30.0:
        return _lan_cache[1]
    addresses: set[str] = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            address = info[4][0]
            if address and not address.startswith("127.") and not address.startswith("169.254."):
                addresses.add(address)
    except OSError:
        pass
    result = sorted(addresses, key=lambda address: (not address.startswith("192.168."), address))
    _lan_cache = (now, result)
    return result


def read_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def atomic_json_write(path: Path, document: dict[str, Any]) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


class Station:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.mode = DEFAULT_MODE
        self.mission_active = False
        self.simulation = None
        self.simulation_clock = 0.0
        self.simulation_speed_mps = 0.30
        self.simulation_time_scale = 1.0
        self.simulation_map_signature = None
        self.map = validate_map(read_json(CONFIG / "map.json"))
        self.graph = read_json(CONFIG / "graph.json")
        self.scene = read_json(RUNTIME_SCENE if RUNTIME_SCENE.exists() else CONFIG / "scene.example.json")
        validate_scene(self.scene, self.map, self.graph)
        validate_graph(self.graph, self.map, self.scene)
        self.telemetry: dict[str, Any] = {"type": "telemetry", "mode": "IDLE", "source": "simulation", "timestamp_ms": 0}
        self.device_config: dict[str, Any] | None = None
        self.packet_received_at: dict[str, float] = {}
        self.events: deque[dict[str, Any]] = deque(maxlen=80)
        self._log_run = None
        self.serial_bridge = SerialBridge(self.receive_packet, self.event)
        self.mqtt_bridge = MqttBridge(self.receive_packet, self.event)
        self.active_transport = "mqtt"
        self.event("DASHBOARD_READY", f"{self.mode} mode ready")

    @property
    def bridge(self):
        return self.mqtt_bridge if self.active_transport == "mqtt" else self.serial_bridge

    def event(self, code: str, message: str) -> None:
        entry = {"timestamp": datetime.now().isoformat(timespec="seconds"), "code": code, "message": message}
        with self.lock:
            self.events.appendleft(entry)
        logging.info("[%s] %s", code, message)

    def receive_packet(self, packet: dict[str, Any]) -> None:
        # Reject before merging: otherwise a single NaN poisons every subsequent
        # HTTP/WebSocket snapshot and can terminate a transport reader thread.
        try:
            json.dumps(packet, allow_nan=False)
            if not isinstance(packet, dict):
                raise ValueError("packet must be an object")
            for key in ("navigation", "pose", "odometry_pose", "left", "right"):
                if key in packet and not isinstance(packet[key], dict):
                    raise ValueError(f"{key} must be an object")
        except (TypeError, ValueError) as exc:
            self.event("PACKET_REJECTED", str(exc))
            return
        packet_type = packet.get("type")
        if packet_type in {"telemetry", "wheel_telemetry", "position_verification"}:
            with self.lock:
                self.packet_received_at[packet_type] = time.monotonic()
        if packet_type == "telemetry":
            with self.lock:
                self.telemetry.update(packet)
                nav_state = packet.get("navigation", {}).get("state", packet.get("state"))
                if self.mode == "hardware" and nav_state in {"ARRIVED", "ERROR", "EMERGENCY_STOP"}:
                    self.mission_active = False
            self._append_telemetry(packet)
        elif packet_type == "wheel_telemetry":
            with self.lock:
                self.telemetry.update({key: value for key, value in packet.items() if key != "timestamp_ms"})
                if self.mode == "hardware" and packet.get("fault_stop") is True:
                    self.mission_active = False
                self.telemetry["wheel_timestamp_ms"] = packet.get("timestamp_ms")
                self.telemetry["type"] = "telemetry"
            self._append_telemetry(packet)
        elif packet_type == "position_verification":
            with self.lock:
                self.telemetry.update({key: value for key, value in packet.items() if key != "timestamp_ms"})
                self.telemetry["type"] = "telemetry"
            self._append_telemetry(packet)
        elif packet_type == "config":
            with self.lock:
                self.device_config = packet
            self.event("CONFIG", f"loaded device configuration revision {packet.get('revision', '?')}")
        elif packet_type in {"event", "ack", "error"}:
            self.event(str(packet_type).upper(), str(packet.get("message", packet_type)))
        else:
            self.event("DEVICE_PACKET", f"unrecognised packet type: {packet_type!r}")

    def _append_telemetry(self, packet: dict[str, Any]) -> None:
        if self._log_run is None:
            self._log_run = LOGS / f"hardware_{datetime.now():%Y%m%d_%H%M%S}.jsonl"
        with self._log_run.open("a", encoding="utf-8") as handle:
            handle.write(json.dumps(packet, allow_nan=False) + "\n")

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            if self.mode == "simulation" and self.simulation is not None:
                engine = self.simulation
                now = time.monotonic()
                dt = engine.config.simulation.dt_s
                steps = min(250, max(0,int((now-self.simulation_clock)*self.simulation_time_scale/dt)))
                # Dijkstra has shared fixed scratch storage, also used by route previews.
                with native_planner_lock:
                    for _ in range(steps):
                        if engine.state.finished:
                            break
                        engine.step()
                self.simulation_clock += steps*dt/self.simulation_time_scale
                self.telemetry = json.loads(engine.core.telemetry_json("SIMULATION", int(engine.state.sim_time_s*1000)+1000))
                self.telemetry["source"] = "simulation_encoder"
                if engine.state.finished:
                    self.mission_active = False
        # DNS/address lookup must not hold the station lock or run at 10 Hz per client.
        addresses = lan_addresses()
        with self.lock:
            snapshot = copy.deepcopy({"mode": self.mode, "mission_active": self.mission_active,
                    "map": self.map, "graph": self.graph, "scene": self.scene,
                    "telemetry": self.telemetry, "events": list(self.events), "connection": self.bridge.snapshot(),
                    "device_config": self.device_config, "protocol_version": PROTOCOL_VERSION,
                    "simulation": {"speed_mps":self.simulation_speed_mps,"time_scale":self.simulation_time_scale,
                                   "has_position":self.simulation is not None},
                    "network": {"dashboard_urls": [f"http://{address}:8000" for address in addresses],
                                "mqtt_port": MQTT_BROKER_PORT,
                                "mqtt_external": not MQTT_LOCAL_BROKER,
                                "remote_dashboard": REMOTE_DASHBOARD}})
            ages = {kind: (time.monotonic() - received) * 1000
                    for kind, received in self.packet_received_at.items()}
        snapshot["telemetry_age_ms"] = ages
        if self.mode == "hardware":
            telemetry = snapshot["telemetry"]
            if ages.get("wheel_telemetry", float("inf")) > 1500:
                telemetry["encoder_healthy"] = False
                telemetry.pop("left", None)
                telemetry.pop("right", None)
                if isinstance(telemetry.get("odometry_pose"), dict):
                    telemetry["odometry_pose"]["valid"] = False
            if ages.get("position_verification", float("inf")) > 1500:
                telemetry["verified"] = telemetry["uwb_valid"] = False
                telemetry.pop("source_mode", None)
            if ages.get("telemetry", float("inf")) > 1500:
                telemetry["position_valid"] = telemetry["position_fresh"] = False
        return snapshot


station = Station()


@asynccontextmanager
async def lifespan(_: FastAPI):
    if MQTT_LOCAL_BROKER and Broker is None:
        raise RuntimeError("amqtt is not installed; run: pip install -r dashboard/requirements.txt")
    broker = Broker({
        "listeners": {"default": {"type": "tcp", "bind": f"0.0.0.0:{MQTT_BROKER_PORT}"}},
        "timeout_disconnect_delay": 0,
        "plugins": {
            "amqtt.plugins.authentication.AnonymousAuthPlugin": {"allow_anonymous": True},
        },
    }) if MQTT_LOCAL_BROKER else None
    broker_started = False
    try:
        if broker is not None:
            try:
                await broker.start()
                broker_started = True
                station.event("MQTT_BROKER_READY", f"0.0.0.0:{MQTT_BROKER_PORT}")
            except OSError as exc:
                station.event("MQTT_BROKER_EXTERNAL", str(exc))
        station.mqtt_bridge.connect(MQTT_BROKER_HOST, MQTT_BROKER_PORT,
                                    MQTT_BROKER_USERNAME, MQTT_BROKER_PASSWORD, MQTT_BROKER_TLS)
        yield
    finally:
        station.serial_bridge.disconnect()
        station.mqtt_bridge.disconnect()
        if broker_started and broker is not None:
            await broker.shutdown()


app = FastAPI(title="Smart Trolley Control Station", version="1.0.0", lifespan=lifespan)
app.mount("/static", StaticFiles(directory=Path(__file__).parent / "static"), name="static")
THREE_BUILD = Path(__file__).parent / "node_modules" / "three" / "build"
THREE_EXAMPLES = Path(__file__).parent / "node_modules" / "three" / "examples" / "jsm"
if THREE_BUILD.exists() and THREE_EXAMPLES.exists():
    app.mount("/vendor/three", StaticFiles(directory=THREE_BUILD), name="three-build")
    app.mount("/vendor/three-examples", StaticFiles(directory=THREE_EXAMPLES), name="three-examples")


@app.get("/")
def index() -> FileResponse:
    if not THREE_BUILD.exists():
        raise HTTPException(503, "dashboard assets missing; run npm install --prefix dashboard")
    return FileResponse(Path(__file__).parent / "static" / "index.html", headers={"Cache-Control": "no-cache"})


@app.get("/api/state")
def state() -> dict[str, Any]:
    return station.snapshot()


@app.get("/api/ports")
def ports() -> list[dict[str, str]]:
    if REMOTE_DASHBOARD:
        return []  # Server USB devices are not the laptop's COM ports.
    return available_ports()


@app.post("/api/mode/{mode}")
def set_mode(mode: str) -> dict[str, Any]:
    if mode not in {"simulation", "hardware"}:
        raise HTTPException(422, "mode must be simulation or hardware")
    require_idle_mission()
    station.mode = mode
    with station.lock:
        if station.simulation is not None:
            station.simulation.close()
            station.simulation=None
        station.telemetry = {"type": "telemetry", "mode": "IDLE"}
        station.packet_received_at.clear()
    station.event("MODE_CHANGED", mode.upper())
    return station.snapshot()


@app.post("/api/connect")
def connect(payload: dict[str, Any]) -> dict[str, Any]:
    transport = str(payload.get("transport", "mqtt")).strip().lower()
    if transport not in {"mqtt", "serial"}:
        raise HTTPException(422, "transport must be mqtt or serial")
    try:
        if transport == "mqtt":
            station.serial_bridge.disconnect()
            station.active_transport = "mqtt"
            station.mqtt_bridge.connect(MQTT_BROKER_HOST, MQTT_BROKER_PORT,
                                        MQTT_BROKER_USERNAME, MQTT_BROKER_PASSWORD, MQTT_BROKER_TLS)
        else:
            if REMOTE_DASHBOARD:
                raise HTTPException(409, "USB COM tersedia di dashboard lokal laptop: http://localhost:8000/")
            port = str(payload.get("port", "")).strip()
            baud_rate = int(payload.get("baud_rate", 115200))
            if not port or baud_rate < 9600 or baud_rate > 2_000_000:
                raise HTTPException(422, "valid serial port and baud rate are required")
            station.mqtt_bridge.disconnect()
            station.active_transport = "serial"
            station.serial_bridge.connect(port, baud_rate)
        with station.lock:
            station.telemetry = {"type": "telemetry", "mode": "IDLE"}
            station.packet_received_at.clear()
            station.device_config = None
    except (TypeError, ValueError, OverflowError) as exc:
        raise HTTPException(422, "invalid connection parameters") from exc
    except (RuntimeError, OSError) as exc:
        raise HTTPException(503, str(exc)) from exc
    return station.bridge.snapshot()


@app.post("/api/disconnect")
def disconnect() -> dict[str, Any]:
    station.bridge.disconnect()
    return station.bridge.snapshot()


@app.post("/api/control")
def control(payload: dict[str, Any]) -> dict[str, Any]:
    kind = str(payload.get("type", ""))
    if station.mode != "hardware" and kind != "estop":
        raise HTTPException(409, "select hardware mode before sending device commands")
    if station.mission_active and kind in {"odometry.set_pose", "position.source", "encoder.zero", "config.defaults"}:
        raise HTTPException(409, "stop navigation before changing the position source or pose")
    try:
        if kind in {"calibration.arm", "calibration.move", "calibration.heartbeat", "geometry.set", "geometry.replace"}:
            from dashboard.calibration import validate_command
            if station.mission_active:
                raise ValidationError("stop navigation before calibration")
            command = validate_command(payload)
        elif kind == "motor.manual":
            linear, angular = validate_motion(payload.get("linear_mps"), payload.get("angular_radps"), 0.60, 2.2)
            command = {"type": kind, "linear_mps": linear, "angular_radps": angular, "heartbeat": bool(payload.get("heartbeat", False))}
        elif kind in {"estop", "estop.reset", "config.get", "config.save", "config.defaults", "pid.test.stop", "navigation.stop", "encoder.zero",
                      "navigation.arm", "navigation.start", "navigation.pause", "navigation.resume", "navigation.cancel"}:
            command = {"type": kind}
        elif kind == "odometry.set_pose":
            values = {name: float(payload[name]) for name in ("x_m", "y_m", "heading_rad")}
            if not all(abs(value) <= 100.0 for value in values.values()) or abs(values["heading_rad"]) > 6.2831854:
                raise ValidationError("initial pose is invalid or out of range")
            command = {"type": kind, **values}
        elif kind == "position.source":
            source = str(payload.get("source", ""))
            if source not in {"encoder_odometry", "external_mock_uwb", "real_uwb"}:
                raise ValidationError("invalid position source")
            command = {"type": kind, "source": source}
        elif kind == "navigation.destination":
            node_id = payload.get("node_id")
            if isinstance(node_id, bool) or not isinstance(node_id, int):
                raise ValidationError("node_id must be an integer")
            if node_id not in {int(n["id"]) for n in station.graph["nodes"]}:
                raise ValidationError("unknown graph node")
            command = {"type": kind, "node_id": node_id}
        elif kind == "motion.configure":
            if station.mission_active:
                raise ValidationError("stop navigation before changing motion limits")
            from dashboard.calibration import calculate
            candidate=read_json(CONFIG / "navigation.json")
            candidate["execution"]=payload["execution"]
            candidate["motion"]=payload["motion"]
            if candidate["execution"].get("enabled") is not True:
                raise ValidationError("hardware distance execution cannot be disabled")
            calculate(candidate,{})
            command={"type":kind,"execution":candidate["execution"],"motion":candidate["motion"]}
        elif kind == "pid.set":
            motor = str(payload.get("motor"))
            if motor not in {"left", "right", "heading"}:
                raise ValidationError("PID target must be left, right or heading")
            kp, ki, kd = validate_pid_gains(payload.get("kp"), payload.get("ki"), payload.get("kd"))
            command = {"type": kind, "motor": motor, "kp": kp, "ki": ki, "kd": kd}
        else:
            raise ValidationError("unsupported control type")
        if kind in {"navigation.arm", "navigation.start", "navigation.resume"}:
            boot_id = (station.device_config or {}).get("boot_id")
            stamp = station.telemetry.get("timestamp_ms")
            received = station.packet_received_at.get("telemetry", 0)
            age = time.monotonic() - received
            if not isinstance(boot_id,int) or not isinstance(stamp,(int,float)) or not 0 <= age <= 1.5:
                raise ValidationError("request current device configuration and fresh telemetry before arming")
            signature=map_signature(station.graph,station.scene)
            if not signature or signature != station.device_config.get("map_signature"):
                raise ValidationError("dashboard map/obstacles differ from firmware; synchronize navigation_scene.json and rebuild before arming")
            # Advance the device clock between telemetry packets; preserve transport latency.
            command.update(boot_id=boot_id,map_signature=signature,command_id=time.monotonic_ns(),timestamp_ms=int(stamp + age * 1000))
        station.bridge.send(command)
        if kind in {"navigation.start", "navigation.resume"}:
            station.mission_active = True
        elif kind in {"navigation.stop", "navigation.cancel", "estop"}:
            station.mission_active = False
        if kind != "motor.manual":
            station.event("COMMAND_SENT", kind)
        return {"ok": True, "command": command}
    except (KeyError, TypeError, OverflowError, ValidationError, RuntimeError, ValueError) as exc:
        raise HTTPException(422, str(exc)) from exc


def require_idle_mission() -> None:
    if station.mission_active:
        raise HTTPException(409, "stop navigation or wait for arrival before editing the map")


@app.post("/api/simulation/{action}")
def simulation_action(action: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
    if station.mode != "simulation" or action not in {"start", "stop", "pause", "resume", "cancel", "reset", "settings"}:
        raise HTTPException(422, "invalid simulation action")
    with station.lock:
        if action=="settings":
            payload=payload or {}
            speed=payload.get("speed_mps",station.simulation_speed_mps)
            scale=payload.get("time_scale",station.simulation_time_scale)
            if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in (speed,scale)) or not .05<=speed<=.5 or not 1<=scale<=10:
                raise HTTPException(422,"simulation speed must be 0.05–0.50 m/s; time scale 1–10")
            if station.mission_active and speed!=station.simulation_speed_mps:
                raise HTTPException(409,"stop simulation before changing trolley speed")
            station.snapshot()
            station.simulation_speed_mps=speed; station.simulation_time_scale=scale
            station.simulation_clock=time.monotonic()
            return {"speed_mps":speed,"time_scale":scale}
        if action in {"pause","resume"}:
            if station.simulation is None: raise HTTPException(409,"no active simulation")
            if action=="pause": station.simulation.core.pause()
            elif not station.simulation.core.resume(1000+round(station.simulation.state.sim_time_s*1000)):
                raise HTTPException(409,"simulation is not paused")
            return {"mission_active":station.mission_active}
        if action=="start" and station.mission_active:
            raise HTTPException(409,"stop the current simulation before starting another mission")
        if action=="reset":
            if station.simulation is not None: station.simulation.close()
            station.simulation=None; station.simulation_map_signature=None
            station.telemetry={"type":"telemetry","source":"simulation","mode":"IDLE","timestamp_ms":0}
            station.mission_active=False
            return {"mission_active":False}
        if station.simulation is not None and action in {"stop","cancel"}:
            engine=station.simulation
            engine.core.stop()
            engine.plant.stop_immediately()
            engine.state.finished=True
            now=1000+round(engine.state.sim_time_s*1000)
            engine.core.update(now)
            station.telemetry=json.loads(engine.core.telemetry_json("SIMULATION",now))
            station.telemetry["source"]="simulation_encoder"
            station.mission_active=False
            return {"mission_active":False}
        if action == "start" and payload:
            from simulator.smart_trolley_sim.simulation import SimulationEngine
            from simulator.smart_trolley_sim.scenario import Scenario
            from simulator.smart_trolley_sim.config import load_simulator_config
            from simulator.smart_trolley_sim.map_loader import load_market_map, Node
            try:
                start = next(n for n in station.graph["nodes"] if n["id"] == payload["start"])
                destination = int(payload["destination"])
                if destination not in {n["id"] for n in station.graph["nodes"]}:
                    raise ValueError("unknown destination")
                if station.simulation is not None:
                    if station.simulation_map_signature!=map_signature(station.graph,station.scene):
                        raise ValueError("map changed; reset simulation to START before continuing")
                    if not station.simulation.begin_encoder_mission(destination,station.simulation_speed_mps):
                        raise ValueError("simulation could not start the next mission")
                    station.simulation_clock=time.monotonic()
                    station.mission_active=True
                    return {"mission_active":True}
                heading = float(payload.get("heading_rad",0))
                if not math.isfinite(heading): raise ValueError("invalid heading")
                config = load_simulator_config()
                config.logging.enabled = False
                config.scene_path = None
                market = load_market_map(CONFIG / "map.json",CONFIG / "graph.json")
                market.graph_json = json.dumps(station.graph,allow_nan=False)
                market.nodes = {n["id"]:Node(n["id"],n["x_m"],n["y_m"],n.get("type","waypoint")) for n in station.graph["nodes"]}
                scenario = Scenario("dashboard_distance","Encoder waypoint simulation",
                    start_x_m=start["x_m"],start_y_m=start["y_m"],start_theta_rad=heading,
                    destination_node=destination,timeout_s=600,
                    navigation_overrides={"execution":{"commissioning_speed_mps":station.simulation_speed_mps}})
                station.simulation = SimulationEngine(scenario,config,market,
                    scene_json_override=json.dumps(station.scene,allow_nan=False),encoder_navigation=True)
                station.simulation_clock = time.monotonic()
                station.simulation_map_signature=map_signature(station.graph,station.scene)
            except (KeyError, StopIteration, ValueError, RuntimeError) as exc:
                raise HTTPException(422,str(exc)) from exc
        station.mission_active = action == "start"
    return {"mission_active": station.mission_active}


@app.post("/api/map")
def update_map(document: dict[str, Any]) -> dict[str, Any]:
    require_idle_mission()
    try:
        candidate = validate_map(copy.deepcopy(document))
        candidate_scene = validate_scene(copy.deepcopy(station.scene), candidate, station.graph)
        # Room dimensions require the coordinated /api/room operation.
        if any(candidate.get(key) != station.map.get(key)
               for key in ("width_m", "height_m", "map_id", "map_version")):
            raise ValidationError("use room resize for dimensions; map identity must match firmware")
        validate_graph(station.graph, candidate, candidate_scene)
        atomic_json_write(CONFIG / "map.json", candidate)
        with station.lock:
            station.map = candidate
        station.event("MAP_SAVED", "map metadata updated")
        return station.map
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/graph")
def update_graph(document: dict[str, Any]) -> dict[str, Any]:
    require_idle_mission()
    """Save user-defined nodes and derive a sparse visibility graph."""
    try:
        candidate = copy.deepcopy(document)
        candidate["edges"] = []
        validate_graph(candidate, station.map, station.scene)
        candidate["edges"] = build_visibility_edges(candidate["nodes"], station.scene)
        validate_graph(candidate, station.map, station.scene)
        validate_scene(station.scene, station.map, candidate)
        atomic_json_write(CONFIG / "graph.json", candidate)
        with station.lock:
            station.graph = candidate
        station.event("GRAPH_SAVED", f"{len(candidate['nodes'])} node(s), {len(candidate['edges'])} visible edge(s)")
        return station.snapshot()
    except (KeyError, TypeError, ValueError, ValidationError) as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/graph/auto-fit")
def auto_fit_graph() -> dict[str, Any]:
    require_idle_mission()
    """Reset all nodes to a tidy room-sized grid and rebuild visibility."""
    try:
        candidate = copy.deepcopy(station.graph)
        candidate["nodes"] = fit_nodes_to_room(candidate.get("nodes", []), station.map, station.scene)
        candidate["edges"] = build_visibility_edges(candidate["nodes"], station.scene)
        validate_graph(candidate, station.map, station.scene)
        validate_scene(station.scene, station.map, candidate)
        atomic_json_write(CONFIG / "graph.json", candidate)
        with station.lock:
            station.graph = candidate
        station.event("GRAPH_AUTO_FIT", f"{len(candidate['nodes'])} node(s) fitted to room")
        return station.snapshot()
    except (KeyError, TypeError, ValueError, ValidationError) as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/room")
def update_room(payload: dict[str, Any]) -> dict[str, Any]:
    require_idle_mission()
    """Resize the dashboard room after every dependent object validates."""
    try:
        candidate_map = copy.deepcopy(station.map)
        candidate_map["width_m"] = payload.get("width_m")
        candidate_map["height_m"] = payload.get("depth_m")
        validate_map(candidate_map)

        candidate_scene = copy.deepcopy(station.scene)
        room = candidate_scene.setdefault("scene", {}).setdefault("room", {})
        room["height"] = payload.get("room_height_m")
        validate_scene(candidate_scene, candidate_map)

        candidate_graph = copy.deepcopy(station.graph)
        graph_map = candidate_graph.setdefault("map", {})
        graph_map["width_m"] = candidate_map["width_m"]
        graph_map["height_m"] = candidate_map["height_m"]
        candidate_graph["nodes"] = fit_nodes_to_room(
            candidate_graph.get("nodes", []), candidate_map, candidate_scene)
        candidate_graph["edges"] = build_visibility_edges(candidate_graph["nodes"], candidate_scene)
        validate_graph(candidate_graph, candidate_map, candidate_scene)
        validate_scene(candidate_scene, candidate_map, candidate_graph)

        atomic_json_write(CONFIG / "map.json", candidate_map)
        atomic_json_write(CONFIG / "graph.json", candidate_graph)
        atomic_json_write(RUNTIME_SCENE, candidate_scene)
        with station.lock:
            station.map = candidate_map
            station.graph = candidate_graph
            station.scene = candidate_scene
        station.event("ROOM_RESIZED", f"{candidate_map['width_m']} x {candidate_map['height_m']} x {room['height']} m")
        return station.snapshot()
    except (KeyError, TypeError, ValueError, ValidationError) as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/scene")
def update_scene(document: dict[str, Any]) -> dict[str, Any]:
    require_idle_mission()
    try:
        candidate_scene = validate_scene(copy.deepcopy(document), station.map, station.graph)
        candidate_graph = copy.deepcopy(station.graph)
        candidate_graph["edges"] = build_visibility_edges(candidate_graph["nodes"], candidate_scene)
        validate_graph(candidate_graph, station.map, candidate_scene)
        atomic_json_write(RUNTIME_SCENE, candidate_scene)
        atomic_json_write(CONFIG / "graph.json", candidate_graph)
        with station.lock:
            station.scene = candidate_scene
            station.graph = candidate_graph
        station.event("SCENE_SAVED", f"{len(candidate_scene['scene']['obstacles'])} obstacle(s); graph visibility rebuilt")
        return station.snapshot()
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/route")
def route(payload: dict[str, Any]) -> dict[str, Any]:
    try:
        config=read_json(CONFIG / "navigation.json")
        start=int(payload["start"])
        heading=payload.get("heading_rad",0.0)
        position=None
        if station.mode=="simulation":
            config["execution"]["commissioning_speed_mps"]=station.simulation_speed_mps
            with station.lock:
                if station.simulation is not None:
                    if station.simulation_map_signature!=map_signature(station.graph,station.scene):
                        raise ValueError("map changed; reset simulation to START before continuing")
                    engine=station.simulation
                    current=engine.core.status()
                    position=(current.x_m,current.y_m)
                    heading=current.heading_rad
                    start=engine.core.find_nearest_node(engine.graph_json,*position,config["path"]["max_graph_snap_distance_m"])
        if station.mode=="hardware" and station.device_config:
            for key in ("geometry","execution","motion"):
                if isinstance(station.device_config.get(key),dict): config[key]=station.device_config[key]
        planned = plan_motion_route(station.graph, station.scene, config,
            start, int(payload["destination"]), heading, position)
        planned["from_current_position"]=position is not None
        station.event("PATH_GENERATED", " -> ".join(map(str, planned["nodes"])))
        return planned
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/navigation/config")
def navigation_config(payload: dict[str, Any]):
    require_idle_mission()
    from dashboard.calibration import calculate
    try:
        candidate=read_json(CONFIG / "navigation.json")
        for key in ("execution","motion"):
            if not isinstance(payload.get(key),dict): raise ValueError(f"missing {key} object")
            candidate[key]=payload[key]
        if candidate["execution"].get("enabled") is not True: raise ValueError("distance execution must remain enabled")
        calculate(candidate,{})
        atomic_json_write(CONFIG / "navigation.json",candidate)
        return {"saved":True,"message":"Host configuration saved; hardware requires apply, read-back and NVS save."}
    except (ValueError,TypeError,RuntimeError) as exc:
        raise HTTPException(422,str(exc)) from exc


@app.post("/api/navigation/scene")
def navigation_scene_snapshot():
    require_idle_mission()
    atomic_json_write(CONFIG / "navigation_scene.json",station.scene)
    return {"saved":True,"map_signature":map_signature(station.graph,station.scene),
            "message":"Firmware scene snapshot saved. Rebuild and upload explicitly before hardware navigation."}


@app.get("/calibration")
def calibration_page():
    return FileResponse(ROOT / "dashboard" / "static" / "calibration.html")


@app.get("/api/calibration/config")
def calibration_config():
    return read_json(CONFIG / "navigation.json")


@app.post("/api/calibration/calculate")
def calibration_calculate(payload: dict[str, Any]):
    from dashboard.calibration import calculate
    try:
        return calculate(payload.get("config", read_json(CONFIG / "navigation.json")), payload.get("request", {}))
    except (ValueError, TypeError, KeyError) as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/calibration/simulate")
def calibration_simulate(payload: dict[str, Any]):
    from dashboard.calibration import simulate
    try:
        return simulate(payload)
    except (ValueError,TypeError) as exc:
        raise HTTPException(422,str(exc)) from exc


@app.post("/api/calibration/report")
def calibration_report(payload: dict[str, Any]):
    # Reports retain provenance, including explicit externally entered measurements.
    try:
        encoded=json.dumps(payload,allow_nan=False)
        if len(encoded)>2_000_000 or payload.get("mode") not in {"hardware","simulation"}:
            raise ValueError("Invalid report size or provenance")
        from uuid import uuid4
        report_id=str(uuid4())
        directory=LOGS / "calibration"
        directory.mkdir(exist_ok=True)
        document={**payload,"id":report_id,"recorded_at":datetime.now().astimezone().isoformat()}
        atomic_json_write(directory / (report_id+".json"),document)
        return {"id":report_id,"url":"/api/calibration/report/"+report_id}
    except (TypeError,ValueError) as exc:
        raise HTTPException(422,str(exc)) from exc


@app.get("/api/calibration/reports")
def calibration_reports(tolerance_deg: float = 1.0):
    from dashboard.calibration import summarize
    reports=[]
    for path in sorted((LOGS / "calibration").glob("*.json"))[-200:]:
        try:
            reports.append(read_json(path))
        except (OSError,ValueError):
            continue
    try:
        return {"reports":reports,"summary":summarize(reports,tolerance_deg)}
    except ValueError as exc:
        raise HTTPException(422,str(exc)) from exc


@app.get("/api/calibration/report/{report_id}")
def calibration_download(report_id: str):
    from uuid import UUID
    try:
        identifier=str(UUID(report_id))
    except ValueError as exc:
        raise HTTPException(422,"Invalid report ID") from exc
    path=LOGS / "calibration" / (identifier+".json")
    if not path.exists():
        raise HTTPException(404,"Report not found")
    return FileResponse(path,filename=path.name,media_type="application/json")


@app.websocket("/ws")
async def websocket(websocket: WebSocket) -> None:
    await websocket.accept()
    try:
        while True:
            await websocket.send_json(station.snapshot())
            await asyncio.sleep(0.10)
    except (WebSocketDisconnect, RuntimeError):
        return


if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=8000, log_level="info")
