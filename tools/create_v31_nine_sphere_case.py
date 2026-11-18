"""Rebuild the v3.1 nine-sphere CATProduct in a new, non-existing directory.

The generated CATProduct keeps nine sphere CATParts and one reference-point
CATPart as direct components. Existing CAD and case directories are never
overwritten. File creation and hierarchy checks are not native-geometry or
route-planning acceptance; record those independently after generation.
"""
from __future__ import annotations

import argparse
import json
import math
import traceback
from pathlib import Path

import pythoncom
import win32com.client
from pycatia.mec_mod_interfaces.part_document import PartDocument
from pycatia.scripts.vba import vba_nothing


ROOT = Path(__file__).resolve().parents[1]
MODEL_DIR = ROOT / "model" / "v3.1_九球案例"
PRODUCT_NAME = "V31_Nine_Sphere_Obstacle_Environment.CATProduct"
RADIUS_MM = 250.0


def _save_sphere(catia, path: Path, name: str, center: tuple[float, float, float]) -> None:
    document = catia.Documents.Add("Part")
    try:
        part = PartDocument(document).part
        geometry = part.hybrid_bodies.add()
        geometry.name = "Obstacle_Sphere_Geometry"
        factory = part.hybrid_shape_factory
        center_point = factory.add_new_point_coord(*center)
        center_point.name = f"{name}_Center"
        geometry.append_hybrid_shape(center_point)
        sphere = factory.add_new_sphere(
            part.create_reference_from_object(center_point),
            vba_nothing,
            RADIUS_MM,
            -math.pi / 2.0,
            math.pi / 2.0,
            0.0,
            2.0 * math.pi,
        )
        sphere.name = name
        # Native CATIA Limitation=1 explicitly creates the complete sphere;
        # angle-limited mode must not masquerade as a whole obstacle sphere.
        sphere.limitation = 1
        geometry.append_hybrid_shape(sphere)
        part.update()
        document.Product.PartNumber = name
        document.SaveAs(str(path))
    finally:
        document.Close()


def _save_reference_points(catia, path: Path, points: list[dict]) -> None:
    document = catia.Documents.Add("Part")
    try:
        part = PartDocument(document).part
        geometry = part.hybrid_bodies.add()
        geometry.name = "Route_Reference_Points"
        factory = part.hybrid_shape_factory
        for item in points:
            point = factory.add_new_point_coord(*item["point"])
            point.name = item["name"]
            geometry.append_hybrid_shape(point)
        part.update()
        document.Product.PartNumber = "Candidate_Points"
        document.SaveAs(str(path))
    finally:
        document.Close()


def _point_specs() -> list[dict]:
    rows: list[dict] = []
    centers = [(-500.0, 0.0, 0.0), (500.0, 0.0, 0.0)]
    index = 1
    for center in centers:
        rows.append({"name": f"Point.{index:02d}", "point": list(center)})
        index += 1
        for offset in ((100.0, 0.0, 0.0), (-100.0, 0.0, 0.0),
                       (0.0, 100.0, 0.0), (0.0, -100.0, 0.0),
                       (0.0, 0.0, 100.0), (0.0, 0.0, -100.0)):
            rows.append({
                "name": f"Point.{index:02d}",
                "point": [center[axis] + offset[axis] for axis in range(3)],
            })
            index += 1
    return rows


def _write_case_support(model_dir: Path, points: list[dict]) -> None:
    profile = {
        "schema_version": 1,
        "label": "v3.1 九球避障案例",
        "model": PRODUCT_NAME,
        "planning_domain": {
            "bounds_mm": [[-1000.0, -1000.0, -1000.0], [1000.0, 1000.0, 1000.0]],
            "ground_enabled": False,
        },
    }
    (model_dir / "workbench_case.json").write_text(
        json.dumps(profile, ensure_ascii=False, indent=2), encoding="utf-8")
    point_rows = "\n".join(
        f"| {item['name']} | " + " | ".join(f"{value:g}" for value in item["point"]) + " |"
        for item in points
    )
    readme = f"""# v3.1 九球避障案例

本目录由 `tools/create_v31_nine_sphere_case.py` 生成。单位为毫米。

## 文件与复制

入口为 `{PRODUCT_NAME}`，根下直接引用 `Sphere_01.CATPart` 至 `Sphere_09.CATPart`
和 `Route_Reference_Points.CATPart`，共 10 个 CATPart。必须复制或压缩整个目录，
同时保留 `workbench_case.json`、说明和生成报告；不要只复制 CATProduct。

## 几何与范围

- 8 个顶点球心为 `(±500, ±500, ±500)`，中心球心为 `(0, 0, 0)`。
- 9 球设计半径均为 `250 mm`，脚本明确设置原生球 `Limitation=1`（整球）。
- 左右面中心分别为 `(-500,0,0)`、`(500,0,0)`；每侧含中心及全局 ±X/±Y/±Z 偏移 100 mm 的 6 点，共 14 点。
- 案例搜索范围为 X/Y/Z 各 `[-1000,1000] mm`，无地面；立方体只作为球心布局参照。
- 工作台从入口旁的 `workbench_case.json` 自动读取范围，并随工程持久化。工程师无需编辑 JSON。

| 点名 | X | Y | Z |
| --- | ---: | ---: | ---: |
{point_rows}

## 工作台操作

在“选择环境模型”选入口 CATProduct，展开后选择 9 个球部件；参考点 Part 用于
“从环境文档选点”或“选择点文档”，按层级选其几何集并读取 14 点。部件名称只用于
识别，不决定环境或参考点角色。完整操作见 `v3.1_使用说明.md`。

## 验证状态

生成报告的 `status=created` 只表示保存及根下 10 个直接组件检查完成。原生整球
角度/模式、中心、半径、面积、读点与单/两管规划和导出仍需分别检查。当前原生
几何验收为待确认，实际结论应以随后产生的独立报告和 `v3.1_实施与决策日志.md` 为准。
"""
    (model_dir / "README.md").write_text(readme, encoding="utf-8")


def run(model_dir: Path = MODEL_DIR) -> dict:
    model_dir = Path(model_dir).resolve()
    if model_dir.exists():
        raise FileExistsError(f"案例目录已存在，不覆盖现有文件：{model_dir}；请使用 --output-dir 指定新目录")
    model_dir.mkdir(parents=True, exist_ok=False)
    sphere_centers = [
        (x, y, z)
        for x in (-500.0, 500.0)
        for y in (-500.0, 500.0)
        for z in (-500.0, 500.0)
    ] + [(0.0, 0.0, 0.0)]
    points = _point_specs()
    report = {
        "status": "failed",
        "model_dir": str(model_dir),
        "units": "mm",
        "cube_edge_mm": 1000.0,
        "cube_center_mm": [0.0, 0.0, 0.0],
        "sphere_radius_mm": RADIUS_MM,
        "sphere_limitation": 1,
        "native_geometry_validation": "pending",
        "sphere_centers_mm": [list(center) for center in sphere_centers],
        "reference_points": points,
        "search_bounds_mm": {"min": [-1000.0, -1000.0, -1000.0],
                              "max": [1000.0, 1000.0, 1000.0]},
        "ground": None,
        "files": [],
    }
    pythoncom.CoInitialize()
    catia = None
    product_document = None
    original_active_document = None
    try:
        catia = win32com.client.GetActiveObject("CATIA.Application")
        before = int(catia.Documents.Count)
        report["catia_documents_before"] = before
        if before:
            original_active_document = catia.ActiveDocument
            report["active_document_before"] = str(original_active_document.Name)
        sphere_paths = []
        for index, center in enumerate(sphere_centers, start=1):
            name = f"Sphere_{index:02d}"
            path = model_dir / f"{name}.CATPart"
            _save_sphere(catia, path, name, center)
            sphere_paths.append(path)
            report["files"].append(path.name)
        point_path = model_dir / "Route_Reference_Points.CATPart"
        _save_reference_points(catia, point_path, points)
        report["files"].append(point_path.name)

        product_document = catia.Documents.Add("Product")
        root = product_document.Product
        root.PartNumber = "V31_Nine_Sphere_Obstacle_Environment"
        root.Name = "V31_Nine_Sphere_Obstacle_Environment"
        for path in sphere_paths + [point_path]:
            root.Products.AddComponentsFromFiles((str(path),), "All")
            root.Products.Item(root.Products.Count).Name = path.stem + ".1"
        root.Update()
        product_path = model_dir / PRODUCT_NAME
        product_document.SaveAs(str(product_path))
        report["files"].append(product_path.name)
        report["product_child_count"] = int(root.Products.Count)
        if report["product_child_count"] != 10:
            raise RuntimeError(f"CATProduct direct child count is {root.Products.Count}, expected 10")
        _write_case_support(model_dir, points)
        report["support_files"] = ["workbench_case.json", "README.md"]
        report["status"] = "created"
        return report
    except Exception:
        report["error"] = traceback.format_exc()
        raise
    finally:
        if product_document is not None:
            try:
                product_document.Close()
            except Exception as exc:
                report.setdefault("cleanup_errors", []).append(str(exc))
        if catia is not None:
            report["catia_documents_after"] = int(catia.Documents.Count)
        if original_active_document is not None:
            try:
                original_active_document.Activate()
                report["active_document_restored"] = str(catia.ActiveDocument.Name) == report["active_document_before"]
            except Exception as exc:
                report["active_document_restored"] = False
                report.setdefault("cleanup_errors", []).append(f"Restore active document: {exc}")
        report_path = model_dir / "v3.1_九球案例_生成报告.json"
        report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        pythoncom.CoUninitialize()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=MODEL_DIR,
                        help="新建案例目录；目录已存在时拒绝覆盖")
    print(json.dumps(run(parser.parse_args().output_dir), ensure_ascii=False, indent=2))
