"""从 CATIA 原生文件导出可独立使用的环境零件。

这个模块只通过 CATIA Automation 读取源文档，不保存或修改源 CATPart。
CATIA 的 COM 集合在不同版本中大小写和返回值略有差异，因此这里把
常用的访问方式集中在几个小函数中，并在没有 CATIA/pywin32 时给出明确
错误。导出的每个 IGES 文件都带有稳定的 ``id`` 和完整的 CATIA 来源路径，
供环境零件的增量更新使用。
"""
from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path
from typing import Any, Iterable

from .environment import write_manifest


def _value(obj: Any, *names: str, default: Any = None) -> Any:
    for name in names:
        try:
            value = getattr(obj, name)
            if value is not None:
                return value
        except Exception:
            continue
    return default


def _name(obj: Any, fallback: str = "") -> str:
    value = _value(obj, "Name", "name", default=fallback)
    return str(value or fallback or "未命名零件")


def _count(collection: Any) -> int:
    value = _value(collection, "Count", "count", default=0)
    try:
        return max(0, int(value))
    except (TypeError, ValueError):
        return 0


def _item(collection: Any, index: int) -> Any:
    for method in ("Item", "item"):
        try:
            return getattr(collection, method)(index)
        except Exception:
            continue
    return None


def _children(obj: Any, *collection_names: str) -> Iterable[Any]:
    for collection_name in collection_names:
        collection = _value(obj, collection_name)
        if collection is None:
            continue
        for index in range(1, _count(collection) + 1):
            child = _item(collection, index)
            if child is not None:
                yield child
        return


def _safe_stem(value: str) -> str:
    text = re.sub(r"[^0-9A-Za-z_\-\u4e00-\u9fff]+", "_", str(value)).strip("_")
    return text or "environment_part"


def _stable_id(source: Path, source_ref: str) -> str:
    payload = f"{source.resolve()}::{source_ref}".encode("utf-8", "surrogatepass")
    return hashlib.sha256(payload).hexdigest()[:20]


def _collection_part(document: Any) -> Any:
    return _value(document, "Part", "part")


def _iter_top_containers(part: Any) -> Iterable[tuple[Any, str]]:
    """Yield top-level bodies and geometrical sets with a CATIA path."""
    for collection_name, label in (("Bodies", "Body"), ("HybridBodies", "HybridBody")):
        collection = _value(part, collection_name, collection_name[0].lower() + collection_name[1:])
        if collection is None:
            continue
        for index in range(1, _count(collection) + 1):
            item = _item(collection, index)
            if item is not None:
                yield item, f"{label}/{_name(item, f'{label}.{index}') }"


def _iter_nested(container: Any, path: str) -> Iterable[tuple[Any, str]]:
    """Yield nested HybridBody/OrderedGeometricalSet containers."""
    for collection_name, label in (("HybridBodies", "HybridBody"),
                                   ("OrderedGeometricalSets", "OrderedGeometricalSet")):
        collection = _value(container, collection_name,
                             collection_name[0].lower() + collection_name[1:])
        if collection is None:
            continue
        for index in range(1, _count(collection) + 1):
            item = _item(collection, index)
            if item is None:
                continue
            child_path = f"{path}/{label}/{_name(item, f'{label}.{index}')}"
            yield item, child_path
            yield from _iter_nested(item, child_path)


def _geometry_items(container: Any) -> list[Any]:
    for collection_name in ("Shapes", "HybridShapes", "shapes", "hybrid_shapes"):
        collection = _value(container, collection_name)
        if collection is not None:
            return [item for index in range(1, _count(collection) + 1)
                    if (item := _item(collection, index)) is not None]
    return []


def _is_reference_geometry(item: Any) -> bool:
    """Return true for datum points/lines that must not become obstacles."""
    text = " ".join(str(value) for value in (
        type(item).__name__, _value(item, "Type", "type", default=""),
        _value(item, "Name", "name", default=""),
    )).casefold()
    return any(token in text for token in ("point", "line", "axis", "datum"))


def _shape_count(container: Any) -> int:
    """Count actual geometry owned directly by a CATIA container."""
    items = _geometry_items(container)
    if items:
        return sum(not _is_reference_geometry(item) for item in items)
    # A Body may expose a single Shape even when Shapes is unavailable.
    return 1 if _value(container, "Shape", "shape") is not None else 0


def _is_visible(document: Any, obj: Any) -> bool:
    """Read CATIA's show flag; unreadable flags are treated as visible."""
    selection = _value(document, "Selection", "selection")
    if selection is None:
        return True
    try:
        selection.Clear()
    except Exception:
        pass
    try:
        selection.Add(obj)
        props = _value(selection, "VisProperties", "vis_properties")
        if props is None:
            return True
        result = props.GetShow()
        if isinstance(result, (tuple, list)):
            result = result[0] if result else 1
        return int(result) != 0
    except Exception:
        return True
    finally:
        try:
            selection.Clear()
        except Exception:
            pass


def _source_document(catia: Any, source: Path):
    """Reuse a document opened in CATIA, otherwise open it read-only by policy."""
    documents = _value(catia, "Documents", "documents")
    if documents is None:
        raise RuntimeError("CATIA 未提供 Documents 集合，无法读取环境零件")
    source_full = str(source.resolve()).casefold()
    for index in range(1, _count(documents) + 1):
        document = _item(documents, index)
        if document is None:
            continue
        full_name = str(_value(document, "FullName", "full_name", default="") or "")
        if full_name and Path(full_name).resolve() == source.resolve():
            return document, False
        if _name(document).casefold() == source.name.casefold() and not full_name:
            return document, False
    try:
        return documents.Open(str(source)), True
    except Exception as exc:
        raise RuntimeError(f"CATIA 无法打开环境文件：{source}") from exc


def _close_if_owned(document: Any, owned: bool) -> None:
    if not owned or document is None:
        return
    try:
        document.Close()
    except Exception:
        pass


def _discover(catia: Any, source: Path) -> tuple[Any, bool, list[dict[str, Any]]]:
    document, owned = _source_document(catia, source)
    part = _collection_part(document)
    if part is None:
        _close_if_owned(document, owned)
        raise ValueError(f"环境文件不是可读取的 CATPart：{source.name}")

    candidates: list[tuple[Any, str]] = []
    for container, path in _iter_top_containers(part):
        candidates.append((container, path))
        candidates.extend(_iter_nested(container, path))

    parts: list[dict[str, Any]] = []
    seen_refs: set[str] = set()
    for container, source_ref in candidates:
        if source_ref in seen_refs or _shape_count(container) <= 0 or not _is_visible(document, container):
            continue
        # source_ref is deliberately self-contained: the CATIA file path and
        # object path travel together in the manifest, so an update can never
        # accidentally resolve a same-named Body from another CATPart.
        full_ref = f"{source.resolve()}::{source_ref}"
        seen_refs.add(source_ref)
        label = _name(container, source_ref.rsplit("/", 1)[-1])
        parts.append({
            "id": _stable_id(source, full_ref),
            "label": label,
            "source_ref": full_ref,
            "container_path": source_ref,
            "source": str(source.resolve()),
            "container_type": type(container).__name__,
            "geometry_count": _shape_count(container),
        })
    if not parts:
        _close_if_owned(document, owned)
        raise ValueError(f"CATPart 中没有可见实体或曲面零件：{source.name}")
    return document, owned, parts


def _catia_client():
    try:
        import win32com.client
        return win32com.client
    except Exception as exc:
        raise RuntimeError("导出 CATIA 环境零件需要安装 pywin32 并启动本机 CATIA") from exc


def _catia_application():
    client = _catia_client()
    try:
        # Prefer the already open CATIA session.  Dispatch may start a second
        # CATIA process and block while the first process owns the document.
        getter = getattr(client, "GetActiveObject", None)
        if getter is not None:
            try:
                return getter("CATIA.Application")
            except Exception:
                pass
        return client.Dispatch("CATIA.Application")
    except Exception as exc:
        raise RuntimeError("无法连接本机 CATIA.Application，请确认 CATIA 已安装并可用") from exc


def inspect_environment(source: str | Path) -> dict[str, Any]:
    """读取 CATPart 内可导出的零件清单，不写出任何文件。"""
    source = Path(source).resolve()
    if not source.is_file():
        raise FileNotFoundError(f"CATIA 环境文件不存在：{source}")
    catia = _catia_application()
    document = owned = None
    try:
        document, owned, parts = _discover(catia, source)
        return {"source": str(source), "parts": parts}
    finally:
        _close_if_owned(document, bool(owned))


def _paste_export(catia: Any, source_document: Any, container: Any, target: Path) -> None:
    """复制单个 CATIA 容器到临时 Part，再以无链接结果导出 IGES."""
    documents = _value(catia, "Documents", "documents")
    if documents is None:
        raise RuntimeError("CATIA 未提供 Documents 集合")
    temporary = None
    source_selection = None
    try:
        temporary = documents.Add("Part")
        source_selection = _value(source_document, "Selection", "selection")
        target_selection = _value(temporary, "Selection", "selection")
        target_part = _collection_part(temporary)
        if source_selection is None or target_selection is None or target_part is None:
            raise RuntimeError("CATIA 文档不支持 Selection/PasteSpecial 导出")
        source_selection.Clear()
        source_selection.Add(container)
        source_selection.Copy()
        target_selection.Clear()
        target_selection.Add(target_part)
        pasted = False
        for mode in ("CATPrtResultWithOutLink", "CATPrtResult"):
            try:
                target_selection.PasteSpecial(mode)
                pasted = True
                break
            except Exception:
                continue
        if not pasted:
            raise RuntimeError("CATIA PasteSpecial 无法复制该零件")
        try:
            target_part.Update()
        except Exception:
            pass
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary.ExportData(str(target), "igs")
    finally:
        try:
            source_selection.Clear()
        except Exception:
            pass
        if temporary is not None:
            try:
                temporary.Saved = True
            except Exception:
                pass
            try:
                temporary.Close()
            except Exception:
                pass


def export_environment_parts(source: str | Path, output_dir: str | Path,
                             selected_refs: list[str] | None = None) -> dict[str, Any]:
    """导出环境零件并写入 ``environment_manifest.json``。

    ``selected_refs`` 用于更新单个 CATIA 来源对象；为空时导出全部可见
    零件。源 CATPart 绝不会调用 Save/SaveAs。
    """
    source = Path(source).resolve()
    output_dir = Path(output_dir).resolve()
    if not source.is_file():
        raise FileNotFoundError(f"CATIA 环境文件不存在：{source}")
    output_dir.mkdir(parents=True, exist_ok=True)
    catia = _catia_application()
    source_document = owned = None
    try:
        source_document, owned, discovered = _discover(catia, source)
        wanted = {str(value) for value in selected_refs or []}
        if wanted:
            discovered = [item for item in discovered if item["source_ref"] in wanted]
            missing = wanted - {item["source_ref"] for item in discovered}
            if missing:
                raise ValueError("CATPart 中找不到指定来源零件：" + ", ".join(sorted(missing)))
        if not discovered:
            raise ValueError("没有选择可导出的环境零件")

        manifest_parts = []
        used_names: set[str] = set()
        for index, item in enumerate(discovered, start=1):
            stem = _safe_stem(item["label"])
            name = f"{stem}.igs"
            if name.casefold() in used_names:
                name = f"{stem}_{index}.igs"
            used_names.add(name.casefold())
            target = output_dir / name
            # 重新定位对象，避免 inspect 过程中的临时集合引用失效。
            ref = item.get("container_path") or item["source_ref"].split("::", 1)[-1]
            container = next((obj for obj, path in _iter_top_containers(_collection_part(source_document))
                              if path == ref), None)
            if container is None:
                for root, root_path in _iter_top_containers(_collection_part(source_document)):
                    for obj, path in _iter_nested(root, root_path):
                        if path == ref:
                            container = obj
                            break
                    if container is not None:
                        break
            if container is None:
                raise RuntimeError(f"无法定位 CATIA 来源零件：{ref}")
            _paste_export(catia, source_document, container, target)
            exported = {**item, "name": name, "path": str(target)}
            manifest_parts.append(exported)
        write_manifest(output_dir, manifest_parts)
        return {"source": str(source), "output_dir": str(output_dir), "parts": manifest_parts}
    finally:
        _close_if_owned(source_document, bool(owned))
