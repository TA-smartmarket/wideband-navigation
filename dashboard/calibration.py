"""Calibration API: Python owns transport/storage, C++ owns the mathematics."""
from __future__ import annotations
import ctypes
import json
import math
import statistics
from pathlib import Path
from simulator.smart_trolley_sim.native_core import load_library

ROOT = Path(__file__).resolve().parents[1]

def calculate(config: dict, request: dict) -> dict:
    library = load_library()
    function = library.nav_calibration_calculate
    function.argtypes = [ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int]
    function.restype = ctypes.c_int
    output = ctypes.create_string_buffer(4096)
    if not function(json.dumps(config, allow_nan=False).encode(),
                    json.dumps(request, allow_nan=False).encode(), output, len(output)):
        raise ValueError("Invalid geometry or calculation input; use finite SI values within commissioning bounds")
    return json.loads(output.value)

def validate_command(payload: dict) -> dict:
    kind = payload.get("type")
    if kind == "calibration.arm":
        if payload.get("confirmed") is not True:
            raise ValueError("Confirm raised wheels or clear floor before arming each test")
        return {"type": kind, "confirmed": True}
    if kind == "calibration.heartbeat":
        return {"type": kind}
    if kind == "geometry.replace":
        config=json.loads((ROOT / "config/navigation.json").read_text())
        geometry=payload.get("geometry")
        if not isinstance(geometry,dict) or set(geometry)!=set(config["geometry"]):
            raise ValueError("Full geometry fields required")
        config["geometry"]=geometry
        calculate(config,{})
        return {"type":kind,"geometry":geometry}
    bounds = ({"left_m": (-3, 3), "right_m": (-3, 3), "speed_mps": (.005, .15)}
              if kind == "calibration.move" else
              {"left_diameter_m": (.10, .16), "right_diameter_m": (.10, .16), "effective_track_m": (.30, .60)})
    if kind not in {"calibration.move", "geometry.set"}:
        raise ValueError("Unknown calibration command")
    result = {"type": kind}
    for name, (low, high) in bounds.items():
        value = payload.get(name)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"{name} must be within [{low}, {high}]")
        result[name] = value
    return result

def simulate(payload: dict) -> dict:
    command = validate_command({**payload, "type": "calibration.move"})
    function = load_library().nav_calibration_simulate
    function.argtypes = [ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_char_p, ctypes.c_int]
    function.restype = ctypes.c_int
    output = ctypes.create_string_buffer(200000)
    if not function(command["left_m"], command["right_m"], command["speed_mps"], output, len(output)):
        raise ValueError("Simulation rejected")
    return json.loads(output.value)

def summarize(reports: list[dict], tolerance_deg: float = 1.0) -> dict:
    if isinstance(tolerance_deg, bool) or not math.isfinite(tolerance_deg) or not 0 < tolerance_deg <= 30:
        raise ValueError("Heading tolerance must be within (0, 30] degrees")
    errors, tracks = [], []
    conditions = set()
    for report in reports:
        if not isinstance(report, dict):
            continue
        if report.get("mode") != "hardware" or report.get("state") != "COMPLETE":
            continue
        actual = report.get("external_angle_deg")
        target = report.get("request", {}).get("angle_deg")
        if not isinstance(actual, (float, int)) or isinstance(actual, bool) or not math.isfinite(actual) or abs(actual) < 5:
            continue
        if isinstance(target, bool) or not isinstance(target, (float, int)) or not math.isfinite(target):
            continue
        errors.append(target-actual)
        left, right = report.get("measured_left_m"), report.get("measured_right_m")
        if all(isinstance(v, (float, int)) and not isinstance(v, bool) and math.isfinite(v) for v in (left, right)):
            try:
                result = calculate(report["config"], {"measured_left_m": left, "measured_right_m": right, "external_angle_deg": actual})
            except (ValueError, KeyError, TypeError):
                continue
            if result["track_valid"]:
                tracks.append(result["recommended_track_m"])
                conditions.add(json.dumps([report.get("payload_kg"),report.get("surface"),report["config"].get("geometry")],sort_keys=True))
    return {"valid_external_hardware_runs": len(errors), "tolerance_deg": tolerance_deg,
            "mean_signed_error_deg": statistics.mean(errors) if errors else None,
            "mae_deg": statistics.mean(map(abs, errors)) if errors else None,
            "rmse_deg": math.sqrt(statistics.mean(e*e for e in errors)) if errors else None,
            "sample_standard_deviation_deg": statistics.stdev(errors) if len(errors)>1 else None,
            "max_absolute_error_deg": max(map(abs, errors)) if errors else None,
            "success_rate": sum(abs(e)<=tolerance_deg for e in errors)/len(errors) if errors else None,
            "robust_track_m": statistics.median(tracks) if len(tracks)>=3 and len(conditions)==1 else None,
            "track_fit_method": "median of independent per-run wheel-distance/angle ratios; at least 3 valid runs under identical recorded geometry/payload/surface conditions",
            "external_overshoot_deg": None, "external_settling_s": None,
            "limitation": "Final external angles cannot establish dynamic overshoot or external settling time"}
