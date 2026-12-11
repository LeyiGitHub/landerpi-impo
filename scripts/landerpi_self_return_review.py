"""Offline sensitivity review of a proposed fixed-body surface exclusion.

Never imported by the robot worker. Surface proximity is a hypothesis, not a
verified echo source. This program writes review artifacts, not robot config.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from deploy.landerpi.scan_guard import analyze_scan

LIMITS = {"advance": .19, "left": .18, "right": .18, "turn": .18}


def load_segments(model):
    segments = model.get("body_segments")
    if not segments:
        raise ValueError("missing_model_slice_segments")
    for segment in segments:
        if len(segment) != 2 or any(len(point) != 2 for point in segment):
            raise ValueError("invalid_model_slice_shape")
        if not all(isinstance(v, (int, float)) and math.isfinite(v)
                   for point in segment for v in point):
            raise ValueError("nonfinite_model_slice")
    return segments


def nearest_surface(x, y, segments):
    best = None
    for (ax, ay), (bx, by) in segments:
        dx, dy = bx-ax, by-ay
        length2 = dx*dx + dy*dy
        fraction = max(0., min(1., ((x-ax)*dx+(y-ay)*dy)/length2)) if length2 else 0.
        sx, sy = ax+fraction*dx, ay+fraction*dy
        gap = math.hypot(x-sx, y-sy)
        if best is None or gap < best[0]:
            best = gap, sx, sy
    return best


def hypothesize_exclusion(message, segments, band_m):
    """Return a copy for counterfactual analysis; never mutate input scans."""
    if not math.isfinite(band_m) or not 0 <= band_m <= .01:
        raise ValueError("band_m_must_be_0_to_0.01")
    if message.get("header", {}).get("frame_id") != "lidar_frame":
        raise ValueError("unregistered_scan_frame")
    if not all(math.isfinite(message[k]) for k in ("angle_min", "angle_increment")):
        raise ValueError("nonfinite_scan_angles")
    result = copy.deepcopy(message)
    evidence = []
    radius = max(math.hypot(v[0], v[1]) for s in segments for v in s)
    for index, distance in enumerate(message["ranges"]):
        if (not isinstance(distance, (float, int)) or not math.isfinite(distance)
                or not message["range_min"] <= distance <= message["range_max"]):
            continue
        # All slice vertices lie inside this radius. A 1 cm band cannot reach
        # points beyond it; bounding also avoids expensive distant comparisons.
        if distance > radius + band_m:
            continue
        angle = message["angle_min"] + index*message["angle_increment"]
        gap, sx, sy = nearest_surface(distance*math.cos(angle), distance*math.sin(angle), segments)
        if gap <= band_m:
            result["ranges"][index] = None
            evidence.append({"index": index, "angle_deg": math.degrees(angle) % 360,
                             "distance_m": distance, "model_gap_m": gap,
                             "model_surface_xy_m": [sx, sy], "source_verified": False})
    return result, evidence


def distance_decisions(message):
    analysis = analyze_scan(message)
    return {name: analysis["clearance_m"][name] > limit
            for name, limit in LIMITS.items()}


def review_capture(path, segments, bands):
    blob = path.read_bytes()
    data = json.loads(blob)
    events = data.get("events", [])
    topics = {e.get("topic") for e in events}
    if not {"/scan_raw", "/scan"} <= topics or data.get("missing_scan_topics"):
        raise ValueError("missing_scan_stream: " + str(path))
    if data.get("truncated"):
        raise ValueError("truncated_capture: " + str(path))
    scans = [e for e in events if e.get("topic") == "/scan"]
    report = {"capture": str(path), "sha256": hashlib.sha256(blob).hexdigest(),
              "frames": len(scans), "bands": []}
    for band in bands:
        row = {"surface_band_mm": band*1000, "hypothetically_removed_points": 0,
               "changed_frames": 0, "blocked_before": {k: 0 for k in LIMITS},
               "blocked_after": {k: 0 for k in LIMITS}, "evidence": []}
        for event in scans:
            message = event["message"]
            altered, evidence = hypothesize_exclusion(message, segments, band)
            before, after = distance_decisions(message), distance_decisions(altered)
            for name in LIMITS:
                row["blocked_before"][name] += not before[name]
                row["blocked_after"][name] += not after[name]
            if evidence:
                row["changed_frames"] += 1
                row["hypothetically_removed_points"] += len(evidence)
                row["evidence"].append({"header": message["header"], "points": evidence})
        report["bands"].append(row)
    return report


def external_probe_review(segments, bands, points):
    """Synthetic points outside a model surface expose over-wide exclusions.

    These are algorithmic probes, not evidence that a real object was detected.
    """
    rows = []
    seen = set()
    for sample in points:
        x, y = sample["lidar_xy_m"]
        gap, sx, sy = nearest_surface(x, y, segments)
        if gap <= 1e-9:
            continue
        key = (round(sx, 4), round(sy, 4))
        if key in seen:
            continue
        seen.add(key)
        nx, ny = (x-sx)/gap, (y-sy)/gap
        for offset in (.003, .005, .01, .02):
            px, py = sx+offset*nx, sy+offset*ny
            actual_gap = nearest_surface(px, py, segments)[0]
            rows.append({"synthetic": True, "surface_offset_m": offset,
                         "actual_nearest_surface_gap_m": actual_gap,
                         "xy_m": [px, py], "range_m": math.hypot(px, py),
                         "would_be_removed_at_band_mm": [b*1000 for b in bands if actual_gap <= b]})
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--near-points", type=Path, required=True)
    parser.add_argument("--captures", type=Path, nargs="+", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Output exists; choose a new review artifact")
    model_blob = args.model.read_bytes()
    model = json.loads(model_blob)
    segments = load_segments(model)
    bands = (.001, .002, .005, .01)
    report = {"offline_only": True, "deployable": False, "configuration_changed": False,
              "motion_commands_sent": False, "model": str(args.model),
              "model_sha256": hashlib.sha256(model_blob).hexdigest(),
              "candidate": "Distance to fixed model slice; all removed points remain unverified hypotheses",
              "excluded_from_decisions": ["live scan freshness", "watchdog", "rear policy", "physical acceptance"],
              "captures": [review_capture(p, segments, bands) for p in args.captures],
              "synthetic_external_probes": external_probe_review(segments, bands,
                  json.loads(args.near_points.read_text())["near_points"])}
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+"\n")
    for band in bands:
        rows = [next(r for r in c["bands"] if r["surface_band_mm"] == band*1000) for c in report["captures"]]
        print(json.dumps({"surface_band_mm": band*1000,
              "removed_points": sum(r["hypothetically_removed_points"] for r in rows),
              "turn_blocked_before": sum(r["blocked_before"]["turn"] for r in rows),
              "turn_blocked_after": sum(r["blocked_after"]["turn"] for r in rows),
              "synthetic_external_probes_removed": sum(band*1000 in r["would_be_removed_at_band_mm"] for r in report["synthetic_external_probes"])}, ensure_ascii=False))


if __name__ == "__main__":
    main()
