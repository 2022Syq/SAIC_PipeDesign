"""Explicit case search bounds, independent of manufacturing clearances."""
from __future__ import annotations

import json
import math
from pathlib import Path


def validate_domain(value):
    if value is None:
        return None
    if not isinstance(value, dict) or value.get("ground_enabled") is not False:
        raise ValueError("案例搜索范围必须明确为无地面模式")
    bounds = value.get("bounds_mm")
    if not isinstance(bounds, (list, tuple)) or len(bounds) != 2:
        raise ValueError("案例搜索范围必须含三轴最小和最大坐标")
    try:
        low, high = [[float(v) for v in row] for row in bounds]
    except (TypeError, ValueError) as exc:
        raise ValueError("案例搜索范围坐标无效") from exc
    if len(low) != 3 or len(high) != 3 or not all(math.isfinite(v) for v in low + high):
        raise ValueError("案例搜索范围必须为有限的三维坐标")
    if any(a >= b for a, b in zip(low, high)):
        raise ValueError("案例搜索范围下限必须小于上限")
    return {"bounds_mm": [low, high], "ground_enabled": False}


def source_case_domain(source):
    """Only apply an explicit adjacent profile to its named CAD entry file."""
    source = Path(source)
    profile = source.parent / "workbench_case.json"
    if not profile.is_file():
        return None
    data = json.loads(profile.read_text(encoding="utf-8-sig"))
    if data.get("model") != source.name:
        return None
    return validate_domain(data.get("planning_domain"))


def domain_from_parts(parts):
    domains = [validate_domain(p.get("planning_domain")) for p in parts]
    selected = [domain for domain in domains if domain is not None]
    if not selected:
        return None
    if any(domain != selected[0] for domain in selected):
        raise ValueError("环境零件来自不同的案例搜索范围，请分别建立工程")
    return selected[0]
