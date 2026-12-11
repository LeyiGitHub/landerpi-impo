"""ROS-independent scan reduction and evidence for LanderPi's motion guard.

Angles are in lidar_frame (0 is forward, positive is left). This module
does not discard close returns, adjust thresholds, or infer their source.
"""
import copy
import math


MIN_RETURNS = {"advance": 8, "rear": 1, "left": 8, "right": 8, "turn": 32}


def analyze_scan(message, topic="/scan"):
    """Retain the original sector/minimum policy and identify its input beams."""
    sectors = {direction: [] for direction in MIN_RETURNS}
    ranges = message["ranges"]
    low, high = message["range_min"], message["range_max"]
    for index, distance in enumerate(ranges):
        if distance is None or not low <= distance <= high:
            continue
        angle = message["angle_min"] + index * message["angle_increment"]
        sample = (distance, index, angle)
        sectors["turn"].append(sample)
        if math.cos(angle) > .70:
            sectors["advance"].append(sample)
        if math.cos(angle) < -.70:
            sectors["rear"].append(sample)
        if math.sin(angle) > .70:
            sectors["left"].append(sample)
        if math.sin(angle) < -.70:
            sectors["right"].append(sample)

    clearance, nearest = {}, {}
    intensities = message.get("intensities") or []
    for direction, samples in sectors.items():
        closest = min(samples) if samples else None
        clearance[direction] = closest[0] if len(samples) >= MIN_RETURNS[direction] else 0
        if closest is None:
            nearest[direction] = None
            continue
        distance, index, angle = closest
        intensity = intensities[index] if index < len(intensities) else None
        if not isinstance(intensity, (int, float)) or not math.isfinite(intensity):
            intensity = None
        neighbors = []
        for j in range(max(0, index-2), min(len(ranges), index+3)):
            value = ranges[j]
            neighbors.append({
                "index": j,
                "angle_deg": round(math.degrees(message["angle_min"] + j*message["angle_increment"]) % 360, 4),
                "distance_m": value if value is not None and low <= value <= high else None,
            })
        nearest[direction] = {"index": index, "angle_deg": round(math.degrees(angle) % 360, 4),
                              "distance_m": distance, "intensity": intensity, "neighbors": neighbors}

    header = message.get("header", {})
    return {"clearance_m": clearance,
            "valid_returns": {d: len(samples) for d, samples in sectors.items()},
            "nearest_returns": nearest,
            "scan": {"topic": topic, "frame_id": header.get("frame_id"),
                     "stamp": copy.deepcopy(header.get("stamp")), "sample_count": len(ranges),
                     "range_min_m": low, "range_max_m": high}}


def stop_evidence(direction, clearance, scan_at, now, analysis, thresholds, velocity):
    """Copy the triggering state; later scans cannot change this event."""
    age = now - scan_at
    if age >= .8:
        cause = "scan_stale"
    elif clearance.get(direction, 0) == 0:
        cause = "insufficient_scan_returns"
    else:
        cause = "near_return"
    return {"direction": direction, "cause": cause, "source_verified": False,
            "stopped_at_monotonic_s": now, "scan_age_s": round(age, 4),
            "clearance_m": copy.deepcopy(clearance),
            "stop_distance_m": thresholds.get(direction, .18),
            "distance_reference": "lidar_origin", "requested_velocity": copy.deepcopy(velocity),
            "scan_analysis": copy.deepcopy(analysis)}
