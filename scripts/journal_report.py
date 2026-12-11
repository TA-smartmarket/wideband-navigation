#!/usr/bin/env python3
"""Export recorded telemetry and independently referenced errors; no invented data."""
from __future__ import annotations

import argparse
import csv
import hashlib
import html
import json
import math
from pathlib import Path
import statistics


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def flatten(packet, prefix=""):
    result = {}
    for key, value in packet.items():
        name = f"{prefix}.{key}" if prefix else key
        if isinstance(value, dict):
            result.update(flatten(value, name))
        elif isinstance(value, list):
            result[name] = json.dumps(value, allow_nan=False)
        else:
            result[name] = value
    return result


def load_rows(source):
    rows, rejected = [], 0
    with source.open(encoding="utf-8") as handle:
        for number, line in enumerate(handle, 1):
            try:
                entry = json.loads(line)
                json.dumps(entry, allow_nan=False)
                if not isinstance(entry, dict):
                    raise ValueError("not an object")
                if entry.get("direction", "rx") != "rx":
                    continue
                packet = entry.get("packet", entry)
                if not isinstance(packet, dict) or not isinstance(packet.get("type"), str):
                    raise ValueError("not a typed packet")
                row = flatten(packet)
                row["source_line"] = number
                row["captured_at"] = entry.get("captured_at", "")
                rows.append(row)
            except (ValueError, TypeError):
                rejected += 1
    return rows, rejected


def error_stats(errors):
    if not errors:
        return None
    ordered = sorted(errors)
    return {"n": len(errors), "mean_error_m": statistics.mean(errors),
            "rmse_m": math.hypot(*errors) / math.sqrt(len(errors)),
            "median_error_m": statistics.median(errors),
            "p95_error_m": ordered[math.ceil(0.95 * len(errors)) - 1],
            "max_error_m": max(errors)}


def compare_truth(rows, truth_path):
    # Exact device-time matching avoids silently inventing clock alignment.
    indexed = {}
    previous = -1
    for row in rows:
        t = row.get("timestamp_ms")
        if not finite(t) or t < 0 or int(t) != t or t <= previous:
            raise ValueError("navigation timestamps must strictly increase; split resets/duplicates into separate sessions")
        previous = t
        indexed[int(t)] = row
    errors, unmatched, invalid = [], 0, 0
    seen = set()
    with truth_path.open(encoding="utf-8-sig", newline="") as handle:
        for ref in csv.DictReader(handle):
            t = int(ref["timestamp_ms"])
            x, y = float(ref["x_m"]), float(ref["y_m"])
            if t < 0 or t in seen or not finite(x) or not finite(y):
                raise ValueError("ground truth needs unique nonnegative timestamps and finite coordinates")
            seen.add(t)
            row = indexed.get(t)
            if row is None:
                unmatched += 1
                continue
            if (row.get("position_valid") is not True or row.get("position_fresh") is not True
                    or not finite(row.get("pose.x_m")) or not finite(row.get("pose.y_m"))):
                invalid += 1
                continue
            error = math.hypot(row["pose.x_m"] - x, row["pose.y_m"] - y)
            if not finite(error):
                raise ValueError("position error overflow")
            row.update({"reference_x_m": x, "reference_y_m": y, "reference_error_m": error})
            errors.append(error)
    return {"metrics": error_stats(errors), "reference_rows": len(seen),
            "unmatched_reference_rows": unmatched, "invalid_pose_pairs": invalid,
            "navigation_without_comparison": len(rows) - len(errors),
            "matching": "exact timestamp_ms, ESP32 uptime; no interpolation"}


def write_csv(path, rows):
    columns = sorted({key for row in rows for key in row})
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            # CSV may be opened in Excel; packet strings are untrusted input.
            writer.writerow({k: "'" + v if isinstance(v, str) and v.lstrip().startswith(("=", "+", "-", "@")) else v
                             for k, v in row.items()})


def trajectory_svg(rows):
    points = [(r.get("pose.x_m"), r.get("pose.y_m")) for r in rows]
    points = [(x, y) for x, y in points if finite(x) and finite(y)]
    if not points:
        return "<p>Tidak ada posisi untuk ditampilkan.</p>"
    xs, ys = zip(*points)
    span = max(max(xs) - min(xs), max(ys) - min(ys), 0.01)
    if not finite(span):
        return "<p>Rentang koordinat terlalu besar.</p>"
    coords = " ".join(f"{20 + (x-min(xs))/span*460:.2f},{480-(y-min(ys))/span*460:.2f}" for x, y in points)
    return f'<svg viewBox="0 0 500 500" role="img" aria-label="Sampel posisi telemetri, X kanan Y atas, skala sama"><polyline fill="none" stroke="#06739b" stroke-width="2" points="{coords}"/></svg><p>Posisi telemetri (estimasi), X kanan / Y atas, skala sama. Rentang X: {min(xs):.3f}–{max(xs):.3f} m; Y: {min(ys):.3f}–{max(ys):.3f} m. Garis menghubungkan sampel, termasuk celah data.</p>'


def generate(source, output, truth=None):
    rows, rejected = load_rows(source)
    nav = [r for r in rows if r.get("type") == "telemetry"]
    manifest_path = source.parent / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8")) if manifest_path.exists() else {}
    comparison = compare_truth(nav, truth) if truth else None
    summary = {"schema_version": 1, "data_origin": manifest.get("data_origin", "unverified_serial"),
               "source": str(source.resolve()), "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
               "packets": len(rows), "navigation_packets": len(nav), "rejected_or_non_packet_lines": rejected,
               "position_invalid_or_missing": sum(r.get("position_valid") is not True for r in nav),
               "position_stale_or_missing": sum(r.get("position_fresh") is not True for r in nav),
               "ground_truth_comparison": comparison,
               "ground_truth_sha256": hashlib.sha256(truth.read_bytes()).hexdigest() if truth else None,
               "experiment": manifest.get("experiment", {}),
               "limitations": "Telemetry pose is an estimate. Source labels are operator declarations. No physical success rate or accuracy percentage inferred. P95 uses nearest rank; samples are not independent trials."}
    output.mkdir(parents=True, exist_ok=False)
    write_csv(output / "telemetry.csv", rows)
    (output / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    preview = html.escape(json.dumps(summary, indent=2, ensure_ascii=False))
    table = "".join("<tr>" + "".join(f"<td>{html.escape(str(r.get(k, '')))}</td>" for k in
                     ("timestamp_ms", "navigation.state", "pose.x_m", "pose.y_m", "reference_error_m")) + "</tr>" for r in nav[:100])
    (output / "preview.html").write_text(f'''<!doctype html><html lang="id"><meta charset="utf-8">
<meta name="viewport" content="width=device-width"><title>Smart Trolley — laporan eksperimen</title>
<style>body{{font:16px system-ui;max-width:1000px;margin:32px auto;padding:16px;color:#152938}}svg{{max-width:500px;border:1px solid #aaa}}pre{{white-space:pre-wrap;overflow-wrap:anywhere;background:#eef3f5;padding:16px}}td,th{{padding:8px;border-bottom:1px solid #ccc}}table{{border-collapse:collapse}}</style>
<h1>Laporan eksperimen Smart Trolley</h1><p>Data asli tidak diubah. Tanpa ground truth independen, akurasi posisi belum dapat dinilai. Ini format proyek untuk reproduksibilitas, bukan sertifikasi standar IEEE.</p>
<p><a href="telemetry.csv">Unduh CSV</a> · <a href="summary.json">Ringkasan JSON</a></p>
{trajectory_svg(nav)}<h2>Metadata dan hasil</h2><pre>{preview}</pre>
<h2>Preview 100 sampel pertama</h2><table><tr><th>Waktu ESP32 (ms)</th><th>State</th><th>X (m)</th><th>Y (m)</th><th>Galat referensi (m)</th></tr>{table}</table></html>''', encoding="utf-8")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="session directory or dashboard JSONL")
    parser.add_argument("--output", type=Path, required=True, help="new report directory (never overwrites)")
    parser.add_argument("--ground-truth", type=Path, help="CSV: timestamp_ms,x_m,y_m; same frame and synchronized device time")
    args = parser.parse_args()
    source = args.input / "packets.jsonl" if args.input.is_dir() else args.input
    try:
        generate(source, args.output, args.ground_truth)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.exit(1, f"Report failed: {exc}\n")
    print(args.output / "preview.html")


if __name__ == "__main__":
    main()
