"""可跨环境快照复用的规划几何缓存；约束和自由区域不进入缓存。"""
from __future__ import annotations

import hashlib
import json
import os
import tempfile
from functools import lru_cache
from pathlib import Path
from zipfile import BadZipFile


@lru_cache(maxsize=256)
def _source_digest(path: str, size: int, mtime_ns: int, ctime_ns: int) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def source_digest(path: Path) -> str:
    """按内容标识源文件，stat 仅用于进程内避免重复读取同一文件。"""
    path = Path(path).resolve()
    stat = path.stat()
    return _source_digest(str(path), stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns)


def mesh_cache_key(path: Path, linear: float, angular: float) -> str:
    # 修改 CAD 读取/网格算法时递增版本；文件路径、名称和工程规则不影响几何。
    payload = ["planning-mesh-v1", Path(path).suffix.lower(), source_digest(path), float(linear), float(angular)]
    return hashlib.sha256(json.dumps(payload, separators=(",", ":")).encode()).hexdigest()


def _atomic_write(path: Path, write) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(prefix=".pending-", dir=path.parent)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            write(stream)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


class GeometryCache:
    def __init__(self, root: Path):
        self.root = Path(root)

    def mesh_path(self, key: str) -> Path:
        # Keep generated paths below Windows' MAX_PATH even when pytest or a
        # packaged run places the cache below a deeply nested temporary folder.
        return self.root / "meshes" / f"{key[:32]}.npz"

    def load_mesh(self, key: str) -> dict | None:
        import numpy as np

        try:
            with np.load(self.mesh_path(key), allow_pickle=False) as arrays:
                mesh = {name: arrays[name].tolist() for name in "xyzijk"}
            if not (len(mesh["x"]) == len(mesh["y"]) == len(mesh["z"])):
                return None
            if not (len(mesh["i"]) == len(mesh["j"]) == len(mesh["k"])):
                return None
            mesh["triangle_count"] = len(mesh["i"])
            return mesh
        except (OSError, ValueError, KeyError, EOFError, BadZipFile):
            return None

    def save_mesh(self, key: str, mesh: dict) -> None:
        import numpy as np

        arrays = {name: np.asarray(mesh[name], dtype="float64" if name in "xyz" else "int64") for name in "xyzijk"}
        _atomic_write(self.mesh_path(key), lambda stream: np.savez(stream, **arrays))

    def section_path(self, mesh_key: str, axis: str, value: float) -> Path:
        key = hashlib.sha256(f"section-v1:{axis}:{float(value).hex()}".encode()).hexdigest()
        return self.root / "sections" / mesh_key[:16] / f"{key[:16]}.json"

    def load_section(self, mesh_key: str, axis: str, value: float) -> list | None:
        try:
            data = json.loads(self.section_path(mesh_key, axis, value).read_text(encoding="utf-8"))
            return data if isinstance(data, list) else None
        except (OSError, ValueError):
            return None

    def save_section(self, mesh_key: str, axis: str, value: float, lines: list) -> None:
        data = json.dumps(lines, separators=(",", ":"), allow_nan=False).encode("utf-8")
        _atomic_write(self.section_path(mesh_key, axis, value), lambda stream: stream.write(data))


@lru_cache(maxsize=None)
def worker_mesh(cache_root: str, mesh_key: str) -> dict:
    """每个截面进程只加载一次所需网格；截线命中时不加载网格。"""
    mesh = GeometryCache(cache_root).load_mesh(mesh_key)
    if mesh is None:
        raise RuntimeError(f"规划网格缓存缺失或损坏：{mesh_key}；请重新规划以重建缓存。")
    return mesh
