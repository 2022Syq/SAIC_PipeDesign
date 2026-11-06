"""环境零件清单、约束校验和独立输入版本。CAD 原文件始终只读。"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
import shutil

from occ_mesh import scan_cad_files

MANIFEST = "environment_manifest.json"


def parts_in(directory):
    """CATIA 名称来自导出清单；单个中性文件没有装配层级时按文件列出。"""
    directory = Path(directory)
    manifest_path = directory / MANIFEST
    metadata = {}
    if manifest_path.is_file():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8-sig"))
        metadata = {p["name"].lower(): p for p in manifest["parts"]}
    result = []
    for path in scan_cad_files(directory):
        item = dict(metadata.get(path.name.lower(), {}))
        item.update(name=path.name)
        item.setdefault("id", hashlib.sha256(path.name.lower().encode("utf-8")).hexdigest()[:20])
        item.setdefault("label", path.name)
        result.append(item)
    if len({p["id"] for p in result}) != len(result):
        raise ValueError("环境零件编号重复，请检查导出清单")
    return result


def write_manifest(directory, parts):
    path = Path(directory) / MANIFEST
    path.write_text(json.dumps({"schema_version": 1, "parts": parts}, ensure_ascii=False,
                               indent=2, allow_nan=False), encoding="utf-8")


def input_signature(directory):
    """快速检测工程保存之后输入文件的外部替换，不重新读取大型 CAD。"""
    directory = Path(directory)
    # UI tests and older saved projects can point at a directory that has
    # since been moved.  A missing source has no files to sign; the later
    # project-open validation still reports a changed input when appropriate.
    if not directory.is_dir():
        return []
    return [{"name": p.name, "size": p.stat().st_size, "mtime_ns": p.stat().st_mtime_ns}
            for p in scan_cad_files(directory)]


def copy_inputs(directory, destination, *, exclude=()):
    """为一次环境变更创建新版本；旧工程引用的 CAD 不被覆盖。"""
    destination = Path(destination)
    destination.mkdir(parents=True, exist_ok=False)
    excluded = {name.lower() for name in exclude}
    kept = []
    for part in parts_in(directory):
        if part["name"].lower() in excluded:
            continue
        shutil.copy2(Path(directory) / part["name"], destination / part["name"])
        kept.append(part)
    return kept


def validate_rule(rule):
    """只开放已进入硬避障计算的参数；仅显示不会参与规划。"""
    if not isinstance(rule, dict):
        raise ValueError("零件约束格式无效")
    role = rule.get("role", "obstacle")
    boundary = rule.get("boundary", "hard" if role == "obstacle" else "none")
    if (role, boundary) not in {("obstacle", "hard"), ("ignore", "none")}:
        raise ValueError("请选择硬障碍或仅显示；地面基准沿用现有工程设置")
    try:
        clearance = float(rule["clearance"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("请填写有效的管外壁净空（mm）") from exc
    if not math.isfinite(clearance) or clearance < 0:
        raise ValueError("管外壁净空必须是有限的非负数字")
    solid = rule.get("solid", True)
    if not isinstance(solid, bool):
        raise ValueError("实体填充必须为布尔值")
    return {"role": role, "boundary": boundary, "clearance": clearance,
            "solid": solid, "soft_penalty": 1.0}
