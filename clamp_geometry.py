"""Directed metal clamp spans on a pipe's final analytic centerline (mm)."""
from collections.abc import Mapping

import numpy as np


def has_clamp_materials(route):
    """A delivered clamp requires identified material on each actual component."""
    if not route.get("clamp_segments"):
        return True
    components = route.get("component_segments")
    return bool(components) and all(isinstance(c, Mapping) and c.get("segments") and
                                    c.get("kind") in {"aluminum", "sleeve", "hose"} for c in components)


def clamp_records(items):
    result = []
    for item in items or ():
        record = {key: item[key] if isinstance(item, Mapping) else getattr(item, key)
                  for key in ("id", "name", "entry", "exit")}
        entry, exit_point = (np.asarray(record[key], dtype=float) for key in ("entry", "exit"))
        if (any(p.shape != (3,) or not np.isfinite(p).all() for p in (entry, exit_point))
                or np.linalg.norm(exit_point - entry) < 1e-8):
            raise ValueError(f"卡扣 {record['name']} 需要两个不同的有限三维坐标")
        result.append({"id": record["id"], "name": record["name"],
                       "entry": entry.tolist(), "exit": exit_point.tolist()})
    return result


def clamp_segment_report(segments, clamps, components=None, tolerance=0.1):
    """Require both ends on one continuous, forward, straight metal run.

    Collinear CAD splits are allowed. Clip each run to its aluminum material
    boundaries before testing the two measured points and their route order.
    """
    from pipe_ui.geometry import RouteCurve

    rows = []
    report = {"valid": True, "segments": rows, "tolerance_mm": tolerance}
    if not clamps:
        return report
    curve = RouteCurve(segments)
    if components and all(c.get("segments") for c in components):
        # Some saved components omit stations. Measure their actual geometry
        # and verify material ownership against the delivered route.
        metal = []
        index = 0
        for component in components:
            end = index + len(component["segments"])
            if component["segments"] != segments[index:end]:
                raise ValueError("卡扣校验时，材料组件与整管中心线不一致")
            if component["kind"] == "aluminum":
                metal.append((curve.marks[index], curve.marks[end]))
            index = end
        if index != len(segments):
            raise ValueError("卡扣校验时，材料组件未覆盖整管中心线")
    else:
        metal = ([(float(c["start_s"]), float(c["end_s"])) for c in components if c["kind"] == "aluminum"]
                 if components is not None else [(0., curve.length)])
    runs = []
    for i, piece in enumerate(curve.pieces):
        if piece.kind != "line":
            continue
        start, end = curve.marks[i:i+2]
        if runs and abs(start-runs[-1][1]) < 1e-8 and np.linalg.norm(piece.direction-runs[-1][3]) < 1e-8:
            runs[-1][1] = end
        else:
            runs.append([start, end, piece.start, piece.direction])

    previous = 0.
    for item in clamp_records(clamps):
        entry, exit_point = np.asarray(item["entry"]), np.asarray(item["exit"])
        row = dict(item, valid=False, entry_s=None, exit_s=None)
        for start, end, origin, axis in runs:
            p, q = (float(np.dot(point-origin, axis)) for point in (entry, exit_point))
            if q <= p or start+q <= previous:
                continue
            for metal_start, metal_end in metal:
                s, t = np.clip([start+p, start+q], start, end)
                if s < max(previous, metal_start)-1e-7 or t > metal_end+1e-7:
                    continue
                e1 = float(np.linalg.norm(origin + (s-start)*axis - entry))
                e2 = float(np.linalg.norm(origin + (t-start)*axis - exit_point))
                if t > s+1e-8 and max(e1, e2) <= tolerance+1e-8:
                    row.update(valid=True, entry_s=float(s), exit_s=float(t),
                               entry_error_mm=e1, exit_error_mm=e2)
                    previous = float(t)
                    break
            if row["valid"]:
                break
        if not row["valid"]:
            row["reason"] = "卡扣入口至出口必须按指定顺序完整落在同一段正向金属直线上"
            report["valid"] = False
        rows.append(row)
    return report
