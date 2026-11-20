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
import shutil
import tempfile
from pathlib import Path
from typing import Any, Iterable

from .environment import write_manifest
from .progress import report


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
    return (text or "environment_part")[:80]


def _display_label(value: str) -> str:
    """Reduce CATIA instance paths to a readable leaf label.

    CATIA often returns a full product occurrence path from Body.Name.  The
    complete value remains in source_ref/container_path; the selector only
    needs the leaf component name.
    """
    pieces = [piece.strip() for piece in str(value).replace("/", "\\").split("\\") if piece.strip()]
    return pieces[-1] if pieces else "未命名零件"


def _stable_id(source: Path, source_ref: str) -> str:
    payload = f"{source.resolve()}::{source_ref}".encode("utf-8", "surrogatepass")
    return hashlib.sha256(payload).hexdigest()[:20]


def _collection_part(document: Any) -> Any:
    return _value(document, "Part", "part")


def _collection_product(document: Any) -> Any:
    """Return the root Product of a CATProduct document."""
    return _value(document, "Product", "product")


def _product_label(product: Any, fallback: str = "Product") -> str:
    """Build a compact label while retaining the CATIA instance name."""
    name = _name(product, fallback)
    part_number = str(_value(product, "PartNumber", "part_number", default="") or "").strip()
    if part_number and part_number != name:
        return f"{part_number} / {name}"
    return name


def _product_children(product: Any) -> list[Any]:
    collection = _value(product, "Products", "products")
    if collection is None:
        return []
    return [item for index in range(1, _count(collection) + 1)
            if (item := _item(collection, index)) is not None]


def _product_tree_node(product: Any, path: str, *, root: bool = False) -> dict[str, Any]:
    children = _product_children(product)
    all_child_nodes = [_product_tree_node(child, f"{path}/Products/{index}")
                       for index, child in enumerate(children, start=1)]
    part_count = sum(int(node["part_count"]) for node in all_child_nodes) if all_child_nodes else 1
    # A leaf Product occurrence represents one CATPart.  It is an assembly
    # selection item in its own right; this tree never descends into a Part's
    # Body/HybridBody/Shape containers.
    return {
        "ref": path,
        "label": _product_label(product, "根装配" if root else "未命名装配件"),
        "kind": "Product" if root or children else "Part",
        "selectable": True,
        "part_count": part_count,
        "children": all_child_nodes,
    }


def _product_tree(root_product: Any) -> list[dict[str, Any]]:
    return [_product_tree_node(root_product, "Product", root=True)]


def _resolve_product_ref(root_product: Any, ref: str) -> Any:
    """Resolve a stable Product/Products/<index> path in a live CATIA tree."""
    pieces = str(ref or "").split("/")
    if not pieces or pieces[0] != "Product" or len(pieces) % 2 == 0:
        raise ValueError(f"CATIA Product 来源引用无效：{ref}")
    current = root_product
    for offset in range(1, len(pieces), 2):
        if pieces[offset] != "Products":
            raise ValueError(f"CATIA Product 来源引用无效：{ref}")
        try:
            index = int(pieces[offset + 1])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"CATIA Product 来源引用无效：{ref}") from exc
        children = _value(current, "Products", "products")
        current = _item(children, index) if children is not None else None
        if current is None:
            raise ValueError(f"CATIA Product 来源对象不存在：{ref}")
    return current


def _validate_product_refs(refs: list[str]) -> list[str]:
    cleaned = [str(ref).strip() for ref in refs if str(ref).strip()]
    if not cleaned:
        raise ValueError("请至少选择一个 Product 装配或 CATPart 部件")
    if len(set(cleaned)) != len(cleaned):
        raise ValueError("环境装配或部件选择重复")
    accepted: list[str] = []
    for ref in sorted(cleaned, key=lambda value: (value.count("/"), value)):
        if any(ref == parent or ref.startswith(parent + "/") for parent in accepted):
            raise ValueError("不能同时选择 Product 和它的子装配或部件")
        accepted.append(ref)
    return accepted


def inspect_product_tree(source: str | Path) -> dict[str, Any]:
    """Read a CATProduct tree without exporting or modifying CAD data."""
    source = Path(source).resolve()
    if not source.is_file():
        raise FileNotFoundError(f"CATIA 环境文件不存在：{source}")
    if source.suffix.lower() != ".catproduct":
        raise ValueError("按 Product 选择必须提供原始 CATProduct 文件")
    catia = _catia_application()
    document = owned = None
    try:
        document, owned = _source_document(catia, source)
        root_product = _collection_product(document)
        if root_product is None:
            raise ValueError(f"环境文件不是可读取的 CATProduct：{source.name}")
        return {"source": str(source), "product_tree": _product_tree(root_product)}
    finally:
        _close_if_owned(document, bool(owned))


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


def _type_name(item: Any) -> str:
    ole = _value(item, "_oleobj_")
    type_info = _value(ole, "GetTypeInfo")
    if callable(type_info):
        try:
            documentation = type_info().GetDocumentation(-1)
            if documentation and documentation[0]:
                return str(documentation[0])
        except Exception:
            pass
    return type(item).__name__


def _is_reference_geometry(item: Any) -> bool:
    """Return true for datum points/lines that must not become obstacles."""
    type_name = _type_name(item).casefold()
    if any(token in type_name for token in (
        "point", "line", "axis", "direction", "datum", "hybridshapeplane",
    )):
        return True
    name = str(_value(item, "Name", "name", default="")).casefold()
    return any(token in name for token in (
        "点", "直线", "曲线", "轴", "基准面", "point", "line", "axis", "datum",
    ))


def _shape_count(container: Any) -> int:
    """Count actual geometry owned directly by a CATIA container."""
    items = _geometry_items(container)
    if items:
        return sum(not _is_reference_geometry(item) for item in items)
    # A Body may expose a single Shape even when Shapes is unavailable.
    return 1 if _value(container, "Shape", "shape") is not None else 0


def _is_visible(document: Any, obj: Any) -> bool:
    """Read CATIA's show flag; unreadable flags are treated as visible."""
    # A few CATIA releases expose the flag directly.  Reading it avoids a
    # Selection round trip for every one of the thousands of bodies in a
    # vehicle Part.  CATIA V5 Body objects commonly do not expose that
    # property, so VisProperties remains the authoritative fallback.
    for attr in ("Visible", "visible", "Show", "show"):
        try:
            value = getattr(obj, attr)
            if isinstance(value, bool):
                return value
            if isinstance(value, (int, float)) and value in (0, 1):
                # CATIA uses the same enum as VisProperties here: 0 means
                # shown and 1 means hidden.
                return int(value) == 0
        except Exception:
            pass
    selection = _value(document, "Selection", "selection")
    if selection is None:
        return True
    try:
        selection.Clear()
        selection.Add(obj)
        props = _value(selection, "VisProperties", "vis_properties")
        if props is None:
            return True
        result = props.GetShow()
        if isinstance(result, (tuple, list)):
            # pycatia/pywin32 expose CATIA's two out-values as
            # ``(CatVisPropertyStatus, CatVisPropertyShow)``.  The status
            # is zero on success; the actual show enum is the last value.
            # Reading result[0] therefore marks every successfully queried
            # object as hidden.
            result = result[-1] if result else 0
        # CATIA's show enum is inverted: 0 = shown, 1 = hidden.
        return int(result) == 0
    except Exception:
        # A visibility query must never make an otherwise valid body vanish.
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
        raise RuntimeError("CATIA 文档服务尚未就绪，请等待启动完成并处理 CATIA 对话框后重试")
    source_resolved = source.resolve()

    def matches(document: Any) -> bool:
        full_name = str(_value(document, "FullName", "full_name", default="") or "")
        if full_name:
            try:
                # Unsaved documents may return only a display name. Never
                # substitute one for an explicitly selected file of that name.
                if Path(full_name).is_absolute() and Path(full_name).resolve() == source_resolved:
                    return True
            except (OSError, ValueError):
                pass
        return False

    # The active document is usually the one the engineer selected.  Checking
    # it first avoids walking every open CATIA document (large sessions can
    # contain dozens of linked Parts and Products).
    active = _value(catia, "ActiveDocument", "active_document")
    if active is not None and matches(active):
        return active, False
    for index in range(1, _count(documents) + 1):
        document = _item(documents, index)
        if document is None:
            continue
        if matches(document):
            return document, False
    try:
        return documents.Open(str(source)), True
    except Exception as exc:
        raise RuntimeError(f"CATIA 无法打开原生文档：{source}；请检查文件及引用依赖、访问权限和 CATIA 对话框。详情：{exc}") from exc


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

    # Bodies are kept as top-level selectable solids.  HybridBodies may hold
    # nested surface sets, so include those descendants as well; reference
    # points/lines are removed by _shape_count before they reach the manifest.
    candidates: list[tuple[Any, str]] = []
    for container, path in _iter_top_containers(part):
        candidates.append((container, path))
        if path.startswith("HybridBody/"):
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
        label = _display_label(_name(container, source_ref.rsplit("/", 1)[-1]))
        parts.append({
            "id": _stable_id(source, full_ref),
            "label": label,
            "source_ref": full_ref,
            "container_path": source_ref,
            "source": str(source.resolve()),
            "container_type": type(container).__name__,
            "geometry_count": _shape_count(container),
        })
    labels: dict[str, list[dict[str, Any]]] = {}
    for item in parts:
        labels.setdefault(item["label"].casefold(), []).append(item)
    for duplicates in labels.values():
        if len(duplicates) < 2:
            continue
        for item in duplicates:
            path_parts = [piece for piece in re.split(r"[\\/]", item["container_path"]) if piece]
            parent = path_parts[-2] if len(path_parts) > 1 else "CATIA 零件"
            item["label"] = f"{_display_label(parent)} / {item['label']}"
        parent_groups: dict[str, list[dict[str, Any]]] = {}
        for item in duplicates:
            parent_groups.setdefault(item["label"].casefold(), []).append(item)
        # The same leaf and parent can repeat for patterned instances. Keep
        # those options distinguishable while the full occurrence path stays
        # available in the manifest for update targeting.
        for repeated in parent_groups.values():
            if len(repeated) > 1:
                for index, item in enumerate(repeated, start=1):
                    item["label"] = f"{item['label']} ({index})"
    if not parts:
        _close_if_owned(document, owned)
        raise ValueError(f"CATPart 中没有可见实体或曲面零件：{source.name}")
    return document, owned, parts


def _catia_client():
    try:
        import win32com.client
        return win32com.client
    except Exception as exc:
        raise RuntimeError("工作台缺少 CATIA COM 组件（pywin32），请使用完整工作台安装包或修复运行环境") from exc


def _catia_application():
    try:
        # Dispatch reuses the running application or asks COM to start CATIA.
        # Neither branch owns the process or may close the engineer's session.
        from pycatia import catia
        application = catia().com_object
    except Exception:
        client = _catia_client()
        try:
            application = client.Dispatch("CATIA.Application")
        except Exception as exc:
            raise RuntimeError("无法连接或自动启动本机 CATIA.Application；请确认 CATIA 已安装、Automation 注册和许可可用，"
                               f"并处理 CATIA 启动对话框后重试。详情：{exc}") from exc
    if _value(application, "Documents", "documents") is None:
        raise RuntimeError("CATIA 已连接，但文档服务尚未就绪；请等待启动完成，处理 CATIA 启动或许可对话框后重试")
    return application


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
        hybrid_shapes = _value(container, "HybridShapes", "hybrid_shapes")
        source_objects = [item for item in _geometry_items(container)
                          if not _is_reference_geometry(item)] if hybrid_shapes is not None else []
        if source_objects:
            for source_object in source_objects:
                source_selection.Add(source_object)
        else:
            source_selection.Add(container)
        source_selection.Copy()
        target_selection.Clear()
        target_body = _item(_value(target_part, "Bodies", "bodies"), 1)
        target_selection.Add(target_body or target_part)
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
        # CATIA V5's IGES exporter rejects Unicode characters anywhere in its
        # SaveAs path.  Export under the ASCII-only system temp directory,
        # then copy the finished neutral file to the user's Unicode workspace.
        ascii_dir = Path(tempfile.gettempdir()).resolve()
        if not str(ascii_dir).isascii():
            ascii_dir = Path("C:/v2_catia_export_tmp")
        ascii_dir.mkdir(parents=True, exist_ok=True)
        handle = tempfile.NamedTemporaryFile(prefix="wp_part_", suffix=".igs",
                                             dir=ascii_dir, delete=False)
        ascii_target = Path(handle.name)
        handle.close()
        ascii_target.unlink(missing_ok=True)
        try:
            temporary.ExportData(str(ascii_target), "igs")
            if not ascii_target.is_file() or ascii_target.stat().st_size == 0:
                raise RuntimeError(f"CATIA IGES 导出没有生成有效文件：{target.name}")
            shutil.copy2(ascii_target, target)
        finally:
            ascii_target.unlink(missing_ok=True)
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


def _iges_has_non_null_directory_entity(path: Path) -> bool:
    """Reject CATIA's nonempty type-0 placeholder, not certify CAD geometry.

    Read only the fixed-width IGES Directory records. OCC still validates and
    meshes the accepted file later; a nonzero entity alone is not that check.
    """
    found_directory = False
    with path.open("rb") as stream:
        for line in stream:
            if len(line) < 80 or line[72:73] != b"D":
                continue
            try:
                sequence, entity_type = int(line[73:80]), int(line[:8])
            except ValueError as exc:
                raise RuntimeError(f"CATIA IGES Directory 记录无效：{path.name}") from exc
            if sequence % 2 == 1:
                found_directory = True
                if entity_type > 0:
                    return True
    if not found_directory:
        raise RuntimeError(f"CATIA IGES 缺少 Directory 记录：{path.name}")
    return False


def _paste_product_export(catia: Any, source_document: Any, product: Any, target: Path) -> None:
    """Copy one Product occurrence into a temporary CATProduct and export it.

    Pasting a Product directly into a Part creates an empty IGES in CATIA V5.
    A temporary CATProduct preserves the occurrence transform and its child
    Part geometry before the neutral export.
    """
    documents = _value(catia, "Documents", "documents")
    if documents is None:
        raise RuntimeError("CATIA 未提供 Documents 集合")
    target = Path(target)
    previous_active = _value(catia, "ActiveDocument", "active_document")
    source_selection = _value(source_document, "Selection", "selection")
    if source_selection is None:
        raise RuntimeError("CATIA 文档不支持 Product Selection/PasteSpecial 导出")
    selected_objects = []
    selection_item = _value(source_selection, "Item2", "Item")
    for index in range(1, int(_value(source_selection, "Count2", "Count", default=0)) + 1):
        selected = selection_item(index)
        value = _value(selected, "Value", "value")
        if value is None:
            raise RuntimeError("无法保留 CATIA 当前选择，请清除选择后重试导出")
        selected_objects.append(value)
    diagnostics = []
    try:
        # CATIA may return a type-0 placeholder even when ExportData succeeds.
        # Only that exact failure gets one fresh-document retry; never reuse it
        # as an obstacle or retry arbitrary Copy/Paste/Update exceptions.
        for attempt in range(2):
            temporary = target_selection = ascii_target = None
            try:
                temporary = documents.Add("Product")
                target_selection = _value(temporary, "Selection", "selection")
                target_product = _collection_product(temporary)
                if target_selection is None or target_product is None:
                    raise RuntimeError("CATIA 文档不支持 Product Selection/PasteSpecial 导出")
                source_document.Activate()
                source_selection.Clear()
                source_selection.Add(product)
                source_selection.Copy()
                temporary.Activate()
                target_selection.Clear()
                target_selection.Add(target_product)
                try:
                    target_selection.PasteSpecial("CATProdCont")
                except Exception as exc:
                    raise RuntimeError(f"CATIA PasteSpecial 无法复制 Product 装配件：{target.name}") from exc
                try:
                    target_product.Update()
                except Exception as exc:
                    raise RuntimeError(f"CATIA 临时 Product 更新失败：{target.name}；{exc}") from exc
                target.parent.mkdir(parents=True, exist_ok=True)
                ascii_dir = Path(tempfile.gettempdir()).resolve()
                if not str(ascii_dir).isascii():
                    ascii_dir = Path("C:/v2_catia_export_tmp")
                ascii_dir.mkdir(parents=True, exist_ok=True)
                handle = tempfile.NamedTemporaryFile(prefix="wp_product_", suffix=".igs",
                                                     dir=ascii_dir, delete=False)
                ascii_target = Path(handle.name)
                handle.close()
                ascii_target.unlink(missing_ok=True)
                temporary.ExportData(str(ascii_target), "igs")
                if not ascii_target.is_file() or ascii_target.stat().st_size == 0:
                    raise RuntimeError(f"CATIA Product IGES 导出没有生成有效文件：{target.name}")
                if not _iges_has_non_null_directory_entity(ascii_target):
                    diagnostic = target.parent / "_diagnostics" / (ascii_target.stem + ".empty.igs")
                    diagnostic.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(ascii_target, diagnostic)
                    diagnostics.append(str(diagnostic))
                    if attempt == 0:
                        continue
                    raise RuntimeError(f"CATIA 导出了空几何：{target.name}；重新复制后仍只有空 IGES 实体。"
                                       f"请检查来源部件的加载和几何状态。诊断文件：{'；'.join(diagnostics)}")
                shutil.copy2(ascii_target, target)
                return
            finally:
                if ascii_target is not None:
                    ascii_target.unlink(missing_ok=True)
                try:
                    if target_selection is not None:
                        target_selection.Clear()
                except Exception:
                    pass
                _close_if_owned(temporary, True)
    finally:
        try:
            source_document.Activate()
            source_selection.Clear()
            for obj in selected_objects:
                source_selection.Add(obj)
        finally:
            if previous_active is not None:
                previous_active.Activate()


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


def export_flat_catpart(source: str | Path, output_dir: str | Path) -> dict[str, Any]:
    """Export one whole CATPart without exposing its internal containers."""
    source = Path(source).resolve()
    output_dir = Path(output_dir).resolve()
    if not source.is_file():
        raise FileNotFoundError(f"CATIA 环境文件不存在：{source}")
    if source.suffix.lower() != ".catpart":
        raise ValueError("整体 CATPart 导出必须提供 CATPart 文件")
    output_dir.mkdir(parents=True, exist_ok=True)
    catia = _catia_application()
    source_document = owned = None
    try:
        source_document, owned = _source_document(catia, source)
        if _collection_part(source_document) is None:
            raise ValueError(f"环境文件不是可读取的 CATPart：{source.name}")
        name = f"{_safe_stem(source.stem)}.igs"
        target = output_dir / name
        # ExportData reads the complete Part; it never saves the source or
        # turns Body/HybridBody names into inferred assembly selection items.
        ascii_dir = Path(tempfile.gettempdir()).resolve()
        if not str(ascii_dir).isascii():
            ascii_dir = Path("C:/v2_catia_export_tmp")
        ascii_dir.mkdir(parents=True, exist_ok=True)
        handle = tempfile.NamedTemporaryFile(prefix="wp_whole_part_", suffix=".igs",
                                             dir=ascii_dir, delete=False)
        ascii_target = Path(handle.name)
        handle.close()
        ascii_target.unlink(missing_ok=True)
        try:
            source_document.ExportData(str(ascii_target), "igs")
            if not ascii_target.is_file() or ascii_target.stat().st_size == 0:
                raise RuntimeError(f"CATIA IGES 导出没有生成有效文件：{target.name}")
            shutil.copy2(ascii_target, target)
        finally:
            ascii_target.unlink(missing_ok=True)
        manifest_parts = [{
            "id": _stable_id(source, "Part"),
            "label": source.stem,
            "source_ref": f"{source}::Part",
            "container_path": "Part",
            "source": str(source),
            "container_type": "Part",
            "name": name,
            "path": str(target),
        }]
        write_manifest(output_dir, manifest_parts)
        return {"source": str(source), "output_dir": str(output_dir), "parts": manifest_parts}
    finally:
        _close_if_owned(source_document, bool(owned))


def export_product_parts(source: str | Path, output_dir: str | Path,
                         selected_refs: list[str]) -> dict[str, Any]:
    """Export selected CATProduct occurrences as one environment object each.

    A Product or leaf Part occurrence is copied to a temporary CATProduct
    through CATIA's PasteSpecial operation.  Its geometry remains one grouped
    obstacle, while the occurrence path keeps repeated instances distinct.
    """
    source = Path(source).resolve()
    output_dir = Path(output_dir).resolve()
    if not source.is_file():
        raise FileNotFoundError(f"CATIA 环境文件不存在：{source}")
    if source.suffix.lower() != ".catproduct":
        raise ValueError("按 Product 导出必须提供原始 CATProduct 文件")
    refs = _validate_product_refs(selected_refs)
    output_dir.mkdir(parents=True, exist_ok=True)
    catia = _catia_application()
    previous_active = _value(catia, "ActiveDocument", "active_document")
    source_document = owned = None
    try:
        source_document, owned = _source_document(catia, source)
        root_product = _collection_product(source_document)
        if root_product is None:
            raise ValueError(f"环境文件不是可读取的 CATProduct：{source.name}")
        tree = _product_tree(root_product)[0]
        nodes: dict[str, dict[str, Any]] = {}

        def index(node: dict[str, Any]) -> None:
            nodes[node["ref"]] = node
            for child in node["children"]:
                index(child)

        index(tree)
        missing = [ref for ref in refs if ref not in nodes]
        if missing:
            raise ValueError("CATProduct 中找不到所选装配件：" + ", ".join(missing))

        manifest_parts = []
        used_names: set[str] = set()
        for index_number, ref in enumerate(refs, start=1):
            report(f"正在导出 {nodes[ref]['label']}", 12+24*(index_number-1)/len(refs),
                   index_number-1, len(refs), "个装配或部件")
            product = _resolve_product_ref(root_product, ref)
            item = nodes[ref]
            stem = _safe_stem(item["label"])
            name = f"{stem}.igs"
            if name.casefold() in used_names:
                name = f"{stem}_{index_number}.igs"
            used_names.add(name.casefold())
            target = output_dir / name
            _paste_product_export(catia, source_document, product, target)
            manifest_parts.append({
                "id": _stable_id(source, ref),
                "label": item["label"],
                "source_ref": f"{source}::{ref}",
                "container_path": ref,
                "source": str(source),
                "container_type": item["kind"],
                "geometry_count": item["part_count"],
                "name": name,
                "path": str(target),
            })
        report("已导出所选环境几何", 36, len(refs), len(refs), "个装配或部件")
        write_manifest(output_dir, manifest_parts)
        return {"source": str(source), "output_dir": str(output_dir), "parts": manifest_parts}
    finally:
        _close_if_owned(source_document, bool(owned))
        if previous_active is not None:
            previous_active.Activate()
