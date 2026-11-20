"""Read arbitrarily named reference points/lines without changing CATIA documents.

Discovery lists Part/geometry-set scopes. Solid modelling bodies are never
searched for candidate points automatically; only an explicitly chosen scope
is measured. CATIA positions are composed from root to leaf occurrence.
"""
from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass
from functools import cached_property
import hashlib
import json
from pathlib import Path
from typing import Any
import uuid

import numpy as np
from .progress import report

from .catia_environment import (
    _catia_application, _close_if_owned, _collection_part, _collection_product,
    _count, _item, _name, _product_children, _source_document, _value,
)


# CatMeasurableName, verified against CATIA's Automation enumeration.
POINT, LINE = 11, 10


def _digest(*values: Any) -> str:
    text = json.dumps(values, ensure_ascii=False, sort_keys=True, allow_nan=False)
    return hashlib.sha256(text.encode("utf-8")).hexdigest()[:32]


def _document_path(document) -> str:
    full_name = str(_value(document, "FullName", default="") or "")
    # Unsaved CATIA documents sometimes return their display name as FullName.
    if not full_name or not Path(full_name).is_absolute():
        return ""
    return str(Path(full_name).resolve())


def _file_version(path: str) -> list[int] | None:
    if path and Path(path).is_file():
        info = Path(path).stat()
        return [info.st_size, info.st_mtime_ns]
    return None


@contextmanager
def _document(path: str | None):
    source = Path(path).resolve() if path else None
    if source is not None:
        if source.suffix.casefold() not in {".catpart", ".catproduct"}:
            raise ValueError("请选择 CATPart 或 CATProduct 参考点文档")
        if not source.is_file():
            raise FileNotFoundError(f"CATIA 参考点文档不存在：{source}")
    catia = _catia_application()
    document, owned = None, False
    try:
        if source is not None:
            document, owned = _source_document(catia, source)
        else:
            document = _value(catia, "ActiveDocument")
            if document is None:
                raise ValueError("请先在 CATIA 中打开参考点文档")
        if _collection_part(document) is None and _collection_product(document) is None:
            raise ValueError("当前文档不是 CATPart 或 CATProduct")
        yield document
    finally:
        _close_if_owned(document, owned)


def _position_components(product) -> tuple:
    from pycatia.in_interfaces.position import Position
    return Position(product.Position).get_components()


def _local_transform(product) -> np.ndarray:
    try:
        components = np.asarray(_position_components(product), dtype=float)
        if components.shape != (12,) or not np.isfinite(components).all():
            raise ValueError("invalid Position components")
    except Exception as exc:
        raise ValueError(f"无法读取装配位置：{_name(product)}") from exc
    transform = np.eye(4)
    # The first three triplets are the X/Y/Z basis vectors, i.e. columns.
    transform[:3, :3] = components[:9].reshape(3, 3).T
    transform[:3, 3] = components[9:]
    return transform


@dataclass
class _Part:
    document: Any
    part: Any
    occurrence: str
    label: str
    ancestry: tuple

    @cached_property
    def transform(self):
        transform = np.eye(4)
        for product in self.ancestry:
            transform = transform @ _local_transform(product)
        return transform


def _parts(document):
    part = _collection_part(document)
    if part is not None:
        yield _Part(document, part, "Part", _name(part), ())
        return

    def visit(product, occurrence, label, ancestry):
        children = _product_children(product)
        if children:
            for index, child in enumerate(children, 1):
                name = _name(child)
                yield from visit(child, f"{occurrence}/Products/{index}:{name}",
                                 f"{label} / {name}", ancestry + (child,))
            return
        reference = _value(product, "ReferenceProduct")
        source_document = _value(reference, "Parent")
        source_part = _collection_part(source_document)
        if source_part is not None:
            yield _Part(source_document, source_part, occurrence, label, ancestry)

    root = _collection_product(document)
    yield from visit(root, f"Product:{_name(root)}", _name(root), ())


def _sets(container, path="Part"):
    """Enumerate only container metadata, never hardware's point/line features."""
    for collection_name in ("HybridBodies", "OrderedGeometricalSets"):
        collection = _value(container, collection_name)
        for index in range(1, _count(collection) + 1):
            child = _item(collection, index)
            if child is None:
                continue
            child_path = f"{path}/{collection_name}/{index}:{_name(child)}"
            yield child, child_path
            yield from _sets(child, child_path)
    # Hybrid design can store geometric sets inside a Body. Expose those sets
    # for explicit selection, without inspecting the Body's Shapes collection.
    bodies = _value(container, "Bodies")
    for index in range(1, _count(bodies) + 1):
        body = _item(bodies, index)
        if body is not None:
            yield from _sets(body, f"{path}/Bodies/{index}:{_name(body)}")


def _shapes(container, path):
    collection = _value(container, "HybridShapes")
    for index in range(1, _count(collection) + 1):
        shape = _item(collection, index)
        if shape is not None:
            yield shape, f"{path}/HybridShapes/{index}:{_name(shape)}"


def _scope_shapes(container, path):
    yield from _shapes(container, path)
    for child, child_path in _sets(container, path):
        yield from _shapes(child, child_path)


def _measurement(context: _Part, shape):
    # pycatia's array wrappers use CATIA SystemService.Evaluate. Calling
    # GetPoint()/GetDirection() directly on late-bound COM loses the out array.
    from pycatia.space_analyses_interfaces.measurable import Measurable
    reference = context.part.CreateReferenceFromObject(shape)
    measurable = context.document.GetWorkbench("SPAWorkbench").GetMeasurable(reference)
    return reference, Measurable(measurable)


def _has_modelling_body(part) -> bool:
    bodies = _value(part, "Bodies")
    for index in range(1, _count(bodies) + 1):
        body = _item(bodies, index)
        if body is None:
            continue
        # Count is enough: do not enumerate a hardware body's modelling tree.
        if _count(_value(body, "Shapes")) or _value(body, "Shape") is not None:
            return True
    return False


def _is_reference_part(context: _Part) -> bool:
    if _has_modelling_body(context.part):
        return False
    found = False
    for shape, _ in _scope_shapes(context.part, "Part"):
        try:
            _, measurable = _measurement(context, shape)
            if int(measurable.geometry_name) not in {POINT, LINE}:
                return False
            found = True
        except Exception:
            # A set containing unmeasurable modelling geometry is not an
            # automatic reference source. It can still be explicitly selected.
            return False
    return found


def _source(document) -> dict:
    return {"path": _document_path(document), "label": _name(document),
            "saved": bool(_value(document, "Saved", default=False))}


def _scope_id(source, context, path):
    return _digest(source, _document_path(context.document), context.occurrence, path)


def _scopes(document, recommend: bool):
    source = _source(document)
    parts = list(_parts(document))
    for index, context in enumerate(parts):
        if recommend:
            report(f"正在检查可选来源 · {context.label}", 15+70*index/len(parts),
                   index, len(parts), "个部件")
        recommended = _is_reference_part(context) if recommend else False
        for container, path in [(context.part, "Part"), *_sets(context.part)]:
            label = context.label if path == "Part" else f"{context.label} / {_name(container)}"
            yield {
                "id": _scope_id(source, context, path), "label": label,
                "recommended": recommended and path == "Part",
                "document": _document_path(context.document), "tree_path": path,
                "occurrence_path": context.occurrence,
            }, context, container


def inspect_references(path: str | None = None) -> dict:
    """Return reference-source scopes in one selected or active CATIA document."""
    with _document(path) as document:
        scopes = [scope for scope, _, _ in _scopes(document, recommend=True)]
        if not scopes:
            raise ValueError("文档中没有可读取的参考 Part 或几何集合")
        report(f"已整理 {len(scopes)} 个可选来源", 93)
        return {"source": _source(document), "scopes": scopes}


def _triple(values, label):
    result = np.asarray(values, dtype=float)
    if result.shape != (3,) or not np.isfinite(result).all():
        raise ValueError(f"{label}必须是三个有效数值")
    return result


def _measure_candidate(source, context, shape, tree_path, scan_id):
    try:
        reference, measurable = _measurement(context, shape)
        geometry = int(measurable.geometry_name)
    except Exception:
        return None  # Non-measurable features are not candidate geometry.
    if geometry not in {POINT, LINE}:
        return None
    rotation, origin = context.transform[:3, :3], context.transform[:3, 3]
    item = {
        "name": _name(shape), "kind": "point" if geometry == POINT else "line",
        "document": _document_path(context.document), "tree_path": tree_path,
        "occurrence_path": context.occurrence,
        "reference": str(_value(reference, "DisplayName", default="") or ""),
    }
    try:
        if geometry == POINT:
            local = _triple(measurable.get_point(), "点坐标")
            item["point"] = (rotation @ local + origin).tolist()
        else:
            values = np.asarray(measurable.get_points_on_curve(), dtype=float)
            if values.shape != (9,) or not np.isfinite(values).all():
                raise ValueError("直线坐标无效")
            coordinates = values.reshape(3, 3) @ rotation.T + origin
            direction = rotation @ _triple(measurable.get_direction(), "直线方向")
            length = np.linalg.norm(direction)
            if length < 1e-12:
                raise ValueError("直线方向为零")
            item.update(point=coordinates[1].tolist(),
                        direction=(direction / length).tolist(),
                        endpoints=[coordinates[0].tolist(), coordinates[2].tolist()])
    except Exception as exc:
        raise ValueError(f"无法测量参考{item['kind'] == 'point' and '点' or '线'}：{item['name']}") from exc
    version = [_file_version(source["path"]), _file_version(item["document"])]
    if (not all(version) or not source["saved"]
            or not bool(_value(context.document, "Saved", default=False))):
        # Unsaved documents have no file revision, and CATIA can recycle a
        # deleted feature's display reference. An explicit rescan requires
        # reassignment instead of silently accepting a replacement object.
        item["scan_id"] = scan_id
    # No CATIA-wide immutable feature GUID exists. Include occurrence,
    # reference, structural path and source/geometry revision; stale bindings
    # must be reselected rather than silently matching by name or proximity.
    item["source_version"] = version
    item["id"] = _digest(source, item)
    return item


def read_references(path: str | None, scope_ids: list[str]) -> dict:
    """Measure only the explicitly selected scopes; return no COM objects."""
    wanted = set(scope_ids or [])
    if not wanted:
        raise ValueError("请选择参考 Part 或几何集合")
    if len(wanted) != len(scope_ids):
        raise ValueError("参考几何来源选择重复")
    with _document(path) as document:
        source = _source(document)
        scopes = {scope["id"]: (scope, context, container)
                  for scope, context, container in _scopes(document, recommend=False)}
        if wanted - scopes.keys():
            raise ValueError("参考来源已变化，请重新选择 Part 或几何集合")
        candidates, groups = [], {}
        scan_id = uuid.uuid4().hex
        # Deduplicate overlapping parent/child containers before counting their
        # actual features. Keep one COM collection per set, not one per shape.
        for index, scope_id in enumerate(scope_ids):
            scope, context, container = scopes[scope_id]
            report("正在统计所选范围的几何对象", 12+8*index/len(scope_ids), index, len(scope_ids), "个来源")
            for child, path in [(container, scope["tree_path"]), *_sets(container, scope["tree_path"])]:
                key = (context.occurrence, path)
                if key not in groups:
                    shapes = _value(child, "HybridShapes")
                    groups[key] = (context, path, shapes, _count(shapes))
        total = sum(count for _, _, _, count in groups.values())
        completed = 0
        for context, path, shapes, count in groups.values():
            for index in range(1, count+1):
                report("正在测量候选点线", 20+65*completed/total, completed, total, "个几何对象")
                shape = _item(shapes, index)
                if shape is not None:
                    tree_path = f"{path}/HybridShapes/{index}:{_name(shape)}"
                    item = _measure_candidate(source, context, shape, tree_path, scan_id)
                    if item is not None:
                        candidates.append(item)
                completed += 1
        report("已扫描所选几何对象", 85, completed, total, "个几何对象")
        if not candidates:
            raise ValueError("所选来源中没有可用的点或直线")
        return {"source": source, "candidates": candidates, "scope_ids": list(scope_ids)}
