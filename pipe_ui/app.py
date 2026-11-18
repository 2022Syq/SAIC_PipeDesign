"""本机工作台服务。后台任务串行执行，浏览器只显示工程师需要的阶段。"""
from __future__ import annotations

import argparse
import copy
from dataclasses import replace
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import json
import mimetypes
import os
from pathlib import Path
import secrets
import shutil
import subprocess
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time
import traceback
from types import SimpleNamespace
from urllib.parse import urlparse
import webbrowser

import settings
from pipe_config import RunConfig, load_run_config, merge_measured_points
from .engineering import (COVERS, SADDLES, config_payload, default_hose, with_specs,
                          parameter_rows, route_view, refresh_route, hose_entry,
                          edit_route, check_pairs)
from .models import ModelStore
from .environment import parts_in, write_manifest, copy_inputs, input_signature, validate_rule
from .endpoint_drafts import from_config, validate_draft, build_config, merge_candidates
from .costing import default_prices, validate_prices, build_costs, route_version, export_xlsx
from .editing import replan_route

ROOT = Path(__file__).resolve().parents[1]
STATIC = Path(__file__).parent / "static"
OUTPUT = ROOT / "outputs" / "ui"


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    temp.replace(path)


def stamp():
    return datetime.now().strftime("%Y%m%d_%H%M%S_%f")


def catia_sources():
    """Enumerate point containers without opening, activating or modifying documents."""
    from main_point import (import_catia, documents_list, document_part, item_name,
                            iter_child_containers, get_hybrid_shapes, collection_count,
                            collection_item, MULTI_POINT_PATTERN, discover_multi_route_point_names)
    caa = import_catia()()
    sources = []
    def visit(document, container, path):
        shapes = get_hybrid_shapes(container)
        names = [item_name(collection_item(shapes, i)) for i in range(1, collection_count(shapes)+1)] if shapes else []
        if any(MULTI_POINT_PATTERN.match(name) for name in names):
            groups = discover_multi_route_point_names(container)
            sources.append({"document": item_name(document), "body": path,
                            "pipe_ids": list(groups)})
        for child in iter_child_containers(container):
            visit(document, child, path+"/"+item_name(child) if path else item_name(child))
    for document in documents_list(caa):
        part = document_part(document)
        if part is not None:
            visit(document, part, "")
    if not sources:
        raise ValueError("打开的 CATIA 零件中没有完整的管路命名点组。请打开包含 START、GOAL 及方向点的零件。")
    return sources


def measure_sources(selected):
    from main_point import (import_catia, select_document, document_part, get_hybrid_body,
                            measure_multi_route_points, measure_named_guardian_points)
    if not selected or len({s["document"] for s in selected}) != 1:
        raise ValueError("请选择同一个 CATIA 零件内的管路点组")
    document = select_document(import_catia()(), selected[0]["document"])
    part = document_part(document)
    bodies = [get_hybrid_body(part, s["body"].replace("/", "\\")) for s in selected]
    spa = document.spa_workbench()
    return {"pipes": measure_multi_route_points(part, spa, bodies),
            "guardians": measure_named_guardian_points(part, spa, bodies),
            "body": [s["body"] for s in selected]}


class Workbench:
    def __init__(self, config_path=None, points_path=None, model_dir=None):
        OUTPUT.mkdir(parents=True, exist_ok=True)
        self.config = load_run_config(config_path, measured=points_path) if config_path else None
        if self.config:
            self.config = with_specs(self.config, {p.pipe_id: p.pipe_spec for p in self.config.pipes})
        self.endpoint_draft = from_config(self.config)
        explicit_input = config_path is not None or model_dir is not None
        self.model_dir = Path(model_dir or (settings.BASE_STEP_DIR if explicit_input else
                                           OUTPUT / "empty_projects" / stamp())).resolve()
        if not explicit_input:
            self.model_dir.mkdir(parents=True, exist_ok=True)
        self.environment_rules_path = OUTPUT / "environment_parts.json"
        self.part_rules = {}
        self.selected_part = None
        self.environment_dirty = False
        if explicit_input and self.environment_rules_path.is_file():
            saved_environment = read_json(self.environment_rules_path)
            saved_dir = Path(saved_environment["model_dir"]).resolve()
            if model_dir is None and saved_dir.is_dir():
                self.model_dir = saved_dir
            if saved_dir == self.model_dir:
                self.part_rules = saved_environment.get("part_rules", {})
                self.selected_part = saved_environment.get("selected_part")
                self.environment_dirty = bool(saved_environment.get("environment_dirty", bool(self.part_rules)))
        self.models = ModelStore(self.model_dir, OUTPUT / "mesh_cache")
        self.models.start()
        self.routes = []
        self.space_path = None
        self.models_by_pipe = {}
        self.stage = "configure"
        self.revision = 0
        self.saved = None
        self.result_project = None
        self.point_source = ("显式配置来源：" + Path(points_path or config_path).name
                             if (points_path or config_path) else "空工程 · 尚未读取管路点")
        self.token = secrets.token_urlsafe(32)
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.lock = threading.RLock()
        self.job = {"status": "idle", "message": "准备导入模型与管路点"}
        self.error = None
        self.planning_process = None
        self.pending_environment_source = None
        prices_path = OUTPUT / "prices.json"
        self.prices = validate_prices(read_json(prices_path)) if prices_path.is_file() else default_prices()
        self.optimization_candidate = None
        self.cancel_optimization = threading.Event()

    def _part_rule(self, name):
        """返回一个环境文件的完整规则，供页面和规划进程共用。"""
        from occ_mesh import component_rule
        from common_space import component_boundary_mode, component_soft_penalty
        path = Path(name)
        role, clearance, solid = component_rule(path, settings)
        configured = None
        for key, value in getattr(self, "part_rules", {}).items():
            if str(key).lower().strip() in {path.name.lower().strip(), path.stem.lower().strip()}:
                configured = value
                break
        if configured:
            role = str(configured.get("role", role))
            clearance = float(configured.get("clearance", clearance))
            solid = bool(configured.get("solid", solid))
            boundary = str(configured.get("boundary", component_boundary_mode(path, role, settings)))
            soft_penalty = float(configured.get("soft_penalty", component_soft_penalty(path, settings)))
        else:
            boundary = component_boundary_mode(path, role, settings)
            soft_penalty = component_soft_penalty(path, settings)
        return {"role": role, "clearance": clearance, "solid": solid,
                "boundary": boundary, "soft_penalty": soft_penalty}

    def _environment_rules(self):
        """生成按实际文件名匹配的可序列化规则表。"""
        items = getattr(self, "models", None)
        items = items.snapshot().get("items", []) if items is not None else []
        return {item["name"]: self._part_rule(item["name"]) for item in items}

    def _save_environment_rules(self):
        path = getattr(self, "environment_rules_path", OUTPUT / "environment_parts.json")
        write_json(path, {"model_dir": str(self.model_dir),
            "part_rules": self.part_rules, "selected_part": self.selected_part,
            "environment_dirty": bool(getattr(self, "environment_dirty", False))})

    def _part_payload(self):
        models = getattr(self, "models", None)
        items = models.snapshot().get("items", []) if models is not None else []
        payload = []
        for item in items:
            rule = self._part_rule(item["name"])
            payload.append({"id": item["id"], "name": item["name"], "label": item.get("label", item["name"]),
                            "status": item.get("status"), "mesh_version": item.get("mesh_version"),
                            "role": rule["role"], "clearance": rule["clearance"],
                            "solid": rule["solid"], "boundary": rule["boundary"],
                            "soft_penalty": rule["soft_penalty"],
                            "bounds": item.get("bounds"), "triangles": item.get("triangles")})
        return payload

    def snapshot(self):
        with self.lock:
            pipes = list(self.config.pipes) if self.config else []
            lookup = {p.pipe_id: p for p in pipes}
            sources = {p.get("source") for p in parts_in(self.model_dir) if p.get("source")} if self.model_dir.is_dir() else set()
            return {"token": self.token, "revision": self.revision, "stage": self.stage,
                    "legacy_readonly": self._legacy_routes(),
                    "prices": copy.deepcopy(getattr(self, "prices", default_prices())),
                    "costs": build_costs(self.routes, self.config, getattr(self, "prices", default_prices())),
                    "optimization_candidate": self._candidate_view(),
                    "model_name": self.model_dir.name,
                    "environment_source_path": next(iter(sources)) if len(sources) == 1 else None,
                    "planning_domain": self._draft().get("metadata", {}).get("planning_domain"),
                    "point_source": self.point_source,
                    "endpoint_draft": copy.deepcopy(self._draft()),
                    "spec_parameter_templates": {spec: parameter_rows(SimpleNamespace(
                        pipe_spec=spec, required_clearance=0., required_hangers=(),
                        engineering_parameters={})) for spec in COVERS},
                    "environment_parts": self._part_payload(),
                    "selected_part": getattr(self, "selected_part", None),
                    "environment_dirty": getattr(self, "environment_dirty", False),
                    "pipes": [{"pipe_id": p.pipe_id, "spec": p.pipe_spec,
                               "start": p.start, "goal": p.goal,
                               "start_dir": p.start_dir, "goal_dir": p.goal_dir,
                               "guardians": [dict(name=g.name, point=g.point) for g in p.required_hangers],
                               "engineering_parameters": dict(p.engineering_parameters),
                               "parameters": parameter_rows(p),
                               "spec_parameters": {key: parameter_rows(replace(p, pipe_spec=key)) for key in COVERS}} for p in pipes],
                    "specs": [{"id": key, "label": f"φ{settings.PIPE_SPECS[key]['outer_diameter']:g} · {settings.PIPE_SPECS[key]['material']}"} for key in COVERS],
                    # Navigation hides finished routes in step 1 without discarding them.
                    "routes": [route_view(r, lookup[r["pipe_id"]]) for r in self.routes] if self.stage == "edit" else [],
                    "has_result": bool(self.routes or self.result_project),
                    "saddles": SADDLES, "saved": self.saved,
                    "job": copy.deepcopy(self.job)}

    def submit(self, name, args):
        with self.lock:
            if self.job["status"] == "running":
                raise ValueError("当前操作尚未完成")
            if args.get("revision", self.revision) != self.revision:
                raise ValueError("页面数据已更新，请刷新后再操作")
            self.job = {"status": "running", "message": name, "action": name, "started_at": time.time()}
            if name == "optimize":
                self.cancel_optimization.clear()
            elif name not in {"accept_optimization", "discard_optimization", "cost_export", "prices", "show_folder"}:
                self.optimization_candidate = None
            self.executor.submit(self._execute, name, args)
        return {"accepted": True}

    def _execute(self, name, args):
        import pythoncom
        pythoncom.CoInitialize()
        try:
            result = getattr(self, "do_"+name)(args)
            with self.lock:
                self.revision += 1
                self.job = {"status": "done", "message": "操作完成", "result": result}
        except Exception as exc:
            log = OUTPUT / "last_error.log"
            log.write_text(traceback.format_exc(), encoding="utf-8")
            with self.lock:
                self.job = {"status": "error", "message": str(exc), "log": str(log)}
        finally:
            pythoncom.CoUninitialize()

    def do_catia_sources(self, args):
        return {"sources": catia_sources()}

    def _draft(self):
        return getattr(self, "endpoint_draft", None) or from_config(self.config)

    def _with_current_environment_domain(self, config):
        """Point-only imports retain the selected environment's search bounds."""
        metadata = dict(config.metadata)
        metadata.pop("planning_domain", None)
        domain = self._draft().get("metadata", {}).get("planning_domain")
        if domain is not None:
            metadata["planning_domain"] = copy.deepcopy(domain)
        return replace(config, metadata=metadata)

    def _input_draft(self, args):
        """Browser edits assignments; measured identities and coordinates stay server-owned."""
        current = self._draft()
        draft = copy.deepcopy(args.get("draft", current))
        for key in ("candidates", "source", "scope_ids", "binding_refresh"):
            if key in current:
                draft[key] = copy.deepcopy(current[key])
            else:
                draft.pop(key, None)
        current_rows = {row["pipe_id"]: row for row in current.get("pipes", [])}
        for row in draft.get("pipes", []):
            original = current_rows.get(row.get("pipe_id"), {})
            row.setdefault("hanger_state", original.get("hanger_state", "unset"))
            row.setdefault("hanger_ids", copy.deepcopy(original.get("hanger_ids", [])))
        # The search domain belongs to the imported environment, not to a
        # browser's stale copy of its previous project metadata.
        domain = current.get("metadata", {}).get("planning_domain")
        draft.setdefault("metadata", {}).pop("planning_domain", None)
        if domain is not None:
            draft["metadata"]["planning_domain"] = copy.deepcopy(domain)
        return validate_draft(draft)

    def _accept_draft(self, draft):
        """Validate before replacing inputs or invalidating an earlier result."""
        normalized = validate_draft(draft)
        if normalized != self._draft():
            self.routes = []
            self.space_path, self.models_by_pipe = None, {}
        self.endpoint_draft = normalized
        return normalized

    def do_reference_sources(self, args):
        if self.stage != "configure":
            raise ValueError("请先返回模型与规格，再读取参考点线")
        from .catia_references import inspect_references
        path = args.get("path")
        if not path and not args.get("active"):
            path = self._choose("选择参考点线文档", [("CATIA 文档", "*.CATPart *.CATProduct")])
            if not path:
                return {"cancelled": True, "message": "已取消选择"}
        return inspect_references(path)

    def do_reference_import(self, args):
        if self.stage != "configure":
            raise ValueError("请先返回模型与规格，再读取参考点线")
        from .catia_references import read_references
        draft = self._input_draft(args)
        result = read_references(args.get("path"), args.get("scope_ids", []))
        result["scope_ids"] = args.get("scope_ids", [])
        self._accept_draft(merge_candidates(draft, result))
        self.point_source = result["source"]["label"]
        report = self.endpoint_draft.get("binding_refresh", {})
        notice = "失效绑定需重新选择，不能用于规划。" if report.get("stale") else ""
        if report.get("legacy_retained"):
            notice += "旧工程坐标已保留，不代表新来源已确认。"
        return {"message": (f"已读取参考点线；绑定候选保留 {report.get('retained', 0)} 个，"
                            f"旧工程保留 {report.get('legacy_retained', 0)} 个，"
                            f"失效 {report.get('stale', 0)} 个；清除未使用旧候选 {report.get('removed_unused', 0)} 个。{notice}")}

    def do_update_draft(self, args):
        if self.stage != "configure":
            raise ValueError("请先返回模型与规格，再修改端点")
        self._accept_draft(self._input_draft(args))
        return {"message": "端点设置已更新"}

    def do_save_draft(self, args):
        if self.stage != "configure":
            raise ValueError("请先返回模型与规格，再保存输入草稿")
        draft = self._input_draft(args)
        folder = Path(args.get("directory") or OUTPUT / "drafts" / stamp())
        path = folder / "ui_project.json"
        write_json(path, {"schema_version": "2.1", "project_kind": "endpoint_draft",
            "endpoint_draft": draft, "model_dir": str(self.model_dir),
            "point_source": self.point_source, "part_rules": self._environment_rules(),
            "selected_part": getattr(self, "selected_part", None),
            "environment_signature": input_signature(self.model_dir)})
        self._accept_draft(draft)
        self.saved = str(folder)
        return {"message": f"草稿已保存：{path}", "path": str(path)}

    def do_import_catia(self, args):
        if self.stage != "configure":
            raise ValueError("规划后不能更换端点，请重新导入工程")
        points = measure_sources(args["sources"])
        ids = {p["pipe_id"] for p in points["pipes"]}
        configured_ids = {p.pipe_id for p in self.config.pipes} if self.config else set()
        if self.config and ids == configured_ids:
            config = merge_measured_points(self.config, points)
        elif self.config and ids and ids < configured_ids:
            selected_pipes = tuple(p for p in self.config.pipes if p.pipe_id in ids)
            selected_clamps = tuple(
                clamp for clamp in self.config.double_clamps
                if clamp.pipe_a in ids and clamp.pipe_b in ids
            )
            configured_guardians = {
                guardian.name
                for pipe in selected_pipes
                for guardian in pipe.required_hangers
            }
            measured_guardians = {
                guardian.get("name")
                for guardian in points["guardians"]
            }
            if measured_guardians.difference(configured_guardians):
                raise ValueError("新点组包含挂点但没有明确的管路归属配置。请先提供挂点绑定，软件不会按名字猜测。")
            subset = RunConfig(
                selected_pipes,
                metadata=self.config.metadata,
                double_clamps=selected_clamps,
            )
            config = merge_measured_points(subset, points)
        else:
            if points["guardians"]:
                raise ValueError("新点组包含挂点但没有明确的管路归属配置。请先提供挂点绑定，软件不会按名字猜测。")
            config = RunConfig.from_dict({"pipes": [{**p, "pipe_spec": "metal_9",
                "pipe_segments": [default_hose("metal_9")]} for p in points["pipes"]]})
        config = self._with_current_environment_domain(config)
        write_json(OUTPUT / "measured_points.json", points)
        self.config = config
        self.endpoint_draft = from_config(config)
        self.point_source = " / ".join(dict.fromkeys(s["document"] for s in args["sources"]))
        self.routes = []
        self.space_path, self.models_by_pipe = None, {}
        return {"message": f"已识别 {len(config.pipes)} 根管路"}

    def do_choose_model(self, args):
        if self.stage != "configure":
            raise ValueError("规划后不能更换环境模型")
        path = args.get("path") or self._choose("选择环境模型", [("环境模型", "*.igs *.iges *.step *.stp *.CATPart *.CATProduct")])
        if not path:
            return {"message": "已取消选择"}
        source = Path(path).resolve()
        if source.suffix.lower() == ".catproduct":
            from .catia_environment import inspect_product_tree
            preview = inspect_product_tree(source)
            self.pending_environment_source = source
            return {"message": "可整选 Product，或选择子 Product / CATPart；选中父节点后子项不重复导出。",
                    "selection_required": True, "selection_kind": "product",
                    "product_tree": preview["product_tree"]}
        self.pending_environment_source = None
        folder = OUTPUT / "imports" / stamp()
        folder.mkdir(parents=True)
        parts = self._import_environment_source(source, folder)
        write_manifest(folder, parts)
        self._adopt_environment(folder, parts, {}, parts[0]["name"])
        message = ("已将 CATPart 整体导入为 1 个环境对象" if source.suffix.lower() == ".catpart"
                   else f"已导入 {len(parts)} 个环境零件")
        return {"message": message, "reset_models": True}

    def do_choose_model_selection(self, args):
        if self.stage != "configure":
            raise ValueError("规划后不能更换环境模型")
        source = self.pending_environment_source
        if source is None:
            raise ValueError("没有待确认的 CATIA 环境文件，请重新选择环境模型")
        refs = args.get("refs")
        if not isinstance(refs, list):
            raise ValueError("Product 选择格式无效")
        folder = OUTPUT / "imports" / stamp()
        folder.mkdir(parents=True)
        if source.suffix.lower() == ".catproduct":
            from .catia_environment import export_product_parts
            result = export_product_parts(source, folder, refs)
            message = f"已导入 {len(result['parts'])} 个环境装配或部件"
        else:
            raise ValueError("待确认的 CATIA 环境文件类型无效，请重新选择")
        parts = result["parts"]
        write_manifest(folder, parts)
        self._adopt_environment(folder, parts, {}, parts[0]["name"])
        self.pending_environment_source = None
        return {"message": message, "reset_models": True}

    @staticmethod
    def _import_environment_source(source, folder, selected_refs=None):
        """CATIA 按原生对象导出；中性文件保留原文件坐标。"""
        source, folder = Path(source).resolve(), Path(folder)
        if source.suffix.lower() == ".catpart":
            from .catia_environment import export_environment_parts, export_flat_catpart
            # Only an existing manifest's explicit legacy container reference
            # retains per-Body update behavior. New CATPart input is one object.
            if selected_refs and all(str(ref).split("::", 1)[-1].startswith(("Body/", "HybridBody/"))
                                     for ref in selected_refs):
                return export_environment_parts(source, folder, selected_refs=selected_refs)["parts"]
            return export_flat_catpart(source, folder)["parts"]
        if source.suffix.lower() == ".catproduct":
            raise ValueError("请通过“选择环境模型”读取 CATProduct 并选择装配或部件")
        if source.suffix.lower() not in {".igs", ".iges", ".step", ".stp"}:
            raise ValueError("请选择 IGES、STEP 或 CATIA 环境文件")
        shutil.copy2(source, folder / source.name)
        part = next(p for p in parts_in(folder) if p["name"] == source.name)
        part["source"] = str(source)
        return [part]

    def _invalidate_environment_result(self):
        # 旧结果已经在返回第一步时保存，不能继续用旧空间编辑新环境。
        self.routes = []
        self.space_path, self.models_by_pipe = None, {}
        self.environment_dirty = True

    def _adopt_environment(self, folder, parts, rules, selected_name):
        if not parts:
            raise ValueError("未找到可用于环境的实体或曲面")
        from planning_domain import source_case_domain, domain_from_parts
        for item in parts:
            if "planning_domain" not in item and item.get("source"):
                domain = source_case_domain(item["source"])
                if domain is not None:
                    item["planning_domain"] = domain
        domain = domain_from_parts(parts)
        write_manifest(folder, parts)
        draft = copy.deepcopy(self._draft())
        draft.setdefault("metadata", {}).pop("planning_domain", None)
        if domain is not None:
            draft["metadata"]["planning_domain"] = domain
        new_models = ModelStore(folder, OUTPUT / "mesh_cache")
        self.endpoint_draft = draft
        # 首次改变默认 base 时也保留旧目录。每次更新都写新目录，不覆盖
        # 用户原始输入及已保存工程引用的版本。
        self.models.close()
        self.model_dir = folder
        self.models = new_models
        self.part_rules = rules
        self.selected_part = selected_name
        self._invalidate_environment_result()
        self._save_environment_rules()
        self.models.start()

    def do_add_part(self, args):
        if self.stage != "configure":
            raise ValueError("请先返回模型与规格，再添加环境零件")
        path = args.get("path") or self._choose("添加环境零件", [("环境零件", "*.igs *.iges *.CATPart")])
        if not path:
            return {"message": "已取消添加"}
        incoming = OUTPUT / "imports" / (stamp()+"_incoming")
        incoming.mkdir(parents=True)
        added = self._import_environment_source(Path(path), incoming)
        original = parts_in(self.model_dir)
        if ({p["name"].lower() for p in original} & {p["name"].lower() for p in added}
                or {p["id"] for p in original} & {p["id"] for p in added}):
            raise ValueError("同名环境零件已存在，请使用“更新零件”替换")
        folder = OUTPUT / "imports" / stamp()
        kept = copy_inputs(self.model_dir, folder)
        for part in added:
            shutil.copy2(incoming / part["name"], folder / part["name"])
        write_manifest(folder, kept+added)
        self._adopt_environment(folder, kept+added, dict(self.part_rules), added[0]["name"])
        return {"message": f"已添加 {len(added)} 个零件；未变化零件继续复用缓存"}

    def do_update_part(self, args):
        if self.stage != "configure":
            raise ValueError("请先返回模型与规格，再更新环境零件")
        name = str(args.get("name", "")).strip()
        part = next((p for p in parts_in(self.model_dir) if p["name"] == name), None)
        if part is None:
            raise ValueError("请选择要更新的环境零件")
        path = args.get("path") or self._choose("更新环境零件", [("环境零件", "*.igs *.iges *.CATPart")])
        if not path:
            return {"message": "已取消更新"}
        incoming = OUTPUT / "imports" / (stamp()+"_incoming")
        incoming.mkdir(parents=True)
        refs = [part["source_ref"]] if part.get("source_ref") and Path(path).suffix.lower()==".catpart" else None
        replacements = self._import_environment_source(Path(path), incoming, selected_refs=refs)
        if len(replacements) != 1:
            raise ValueError("当前更新必须对应一个零件，请选择该件 IGES 或含原对象的 CATPart")
        replacement = replacements[0]
        folder = OUTPUT / "imports" / stamp()
        kept = copy_inputs(self.model_dir, folder, exclude=[name])
        shutil.copy2(incoming / replacement["name"], folder / name)
        updated_part = {**replacement, "id": part["id"], "name": name, "label": part["label"]}
        # 原生来源引用沿用原件；下次仍可以只导出这一件。
        if part.get("source_ref") and not updated_part.get("source_ref"):
            updated_part["source_ref"] = part["source_ref"]
        write_manifest(folder, kept+[updated_part])
        self._adopt_environment(folder, kept+[updated_part], dict(self.part_rules), name)
        return {"message": f"已更新 {part['label']}；其他零件继续复用缓存"}

    def do_update_part_rule(self, args):
        if self.stage != "configure":
            raise ValueError("请先返回模型与规格，再设置环境零件约束")
        name = str(args.get("name", "")).strip()
        if not name or not any(item["name"] == name for item in self.models.snapshot().get("items", [])):
            raise ValueError("请选择要设置约束的环境零件")
        rule = validate_rule(args.get("rule"))
        if rule == self._part_rule(name):
            return {"message": "零件约束没有变化"}
        self.part_rules[name] = rule
        self.selected_part = name
        self._invalidate_environment_result()
        self._save_environment_rules()
        return {"message": f"已保存 {name} 的环境约束；请重新生成规划"}

    @staticmethod
    def _choose(title, types):
        import tkinter as tk
        from tkinter import filedialog
        root = tk.Tk()
        root.withdraw()
        root.attributes("-topmost", True)
        try:
            return filedialog.askopenfilename(title=title, filetypes=types, parent=root)
        finally:
            root.destroy()

    def do_open_project(self, args):
        path = args.get("path") or self._choose("打开保存的管路工程或规划结果", [("管路工程", "*.json")])
        if not path:
            return {"message": "已取消打开"}
        data = read_json(path)
        if data.get("project_kind") == "endpoint_draft" or ("pipes" in data and "config" not in data):
            config = RunConfig.from_dict(data) if "pipes" in data else None
            if config is not None and "model_dir" not in data:
                config = self._with_current_environment_domain(config)
            draft = validate_draft(data["endpoint_draft"]) if config is None else from_config(config)
            model_dir = Path(data.get("model_dir", self.model_dir))
            if not model_dir.is_dir():
                raise ValueError("工程环境目录不存在，请恢复环境目录后打开")
            reset_models = model_dir != self.model_dir
            if reset_models:
                self.models.close()
                self.models = ModelStore(model_dir, OUTPUT / "mesh_cache")
                self.models.start()
            self.model_dir, self.config = model_dir, config
            self.endpoint_draft = draft
            self.routes, self.space_path, self.models_by_pipe = [], None, {}
            self.stage = "configure"
            self.point_source = data.get("point_source", (draft.get("source") or {}).get(
                "label", ("旧工程来源：" if config is not None else "输入草稿：") + Path(path).name))
            if config is None:
                self.part_rules = data.get("part_rules", {})
                self.selected_part = data.get("selected_part")
            self.environment_dirty = True
            self.result_project = None
            self.saved = str(Path(path).resolve().parent)
            self._save_environment_rules()
            return {"message": "已打开输入草稿", "reset_models": reset_models}
        if "config" in data:
            config = RunConfig.from_dict(data["config"])
            model_dir = Path(data["model_dir"])
        else:
            # Existing engineered JSON belongs to the currently selected input
            # project; never infer a different set of endpoints from it.
            if not self.config:
                raise ValueError("请先读取对应管路点，或打开工作台保存的完整工程")
            config, model_dir = self.config, self.model_dir
        raw = data.get("routes", [])
        if data.get("environment_signature") is not None and data["environment_signature"] != input_signature(model_dir):
            raise ValueError("该工程的环境文件已被外部替换，请重新导入并规划，不能沿用旧校核结果")
        if {r.get("pipe_id") for r in raw} != {p.pipe_id for p in config.pipes}:
            raise ValueError("工程路线与已识别的管路编号不一致")
        if any(not r.get("segments") or r.get("diagnostic_only") for r in raw):
            raise ValueError("结果包含未生成工程曲线的诊断路线，不能作为完整编辑工程打开")
        space_path = data.get("space_path")
        legacy = any(r.get("constraint_version") != "v3" for r in raw)
        models_by_pipe = {} if legacy else self._load_collision_models(config, space_path)
        pipes = {p.pipe_id: p for p in config.pipes}
        if legacy:
            updated = copy.deepcopy(raw)
            for route in updated:
                route.update(exportable=False, formal_valid=False, legacy_readonly=True)
        else:
            updated = [refresh_route(r, pipes[r["pipe_id"]], hose_entry(r, pipes[r["pipe_id"]]),
                        models_by_pipe.get(r["pipe_id"])) for r in raw]
            if any(not r["geometry_report"]["valid"] or not r["protected_waypoint_geometry"]["valid"] for r in updated):
                raise ValueError("工程曲线与固定起终点、接口方向或挂点不一致，原工程已保留")
            check_pairs(updated, config)
        draft = validate_draft(data["endpoint_draft"]) if "endpoint_draft" in data else from_config(config)
        reset_models = model_dir != self.model_dir
        if reset_models:
            self.models.close()
            self.model_dir = model_dir
            self.models = ModelStore(model_dir, OUTPUT / "mesh_cache")
            self.models.start()
        self.config, self.routes, self.stage = config, updated, "edit"
        self.prices = validate_prices(data.get("prices", default_prices()))
        for route in self.routes:
            route["route_version"] = route_version(route)
        self.endpoint_draft = draft
        self.point_source = data.get("point_source", "已保存工程（未记录点来源）")
        self.part_rules = data.get("part_rules", {})
        self.selected_part = data.get("selected_part")
        self.environment_dirty = False
        self._save_environment_rules()
        self.space_path, self.models_by_pipe = space_path, models_by_pipe
        self.saved = str(Path(path).resolve().parent)
        self.result_project = str(Path(path).resolve())
        if "config" not in data:
            # Raw route JSON needs its matched inputs saved for later restoration.
            self.save_project(OUTPUT / "sessions" / ("opened_"+stamp()))
        return {"message": "已打开旧规则工程，只读查看；请明确转换并完成 v3 复核后编辑或导出" if legacy else "已打开工程路线", "reset_models": reset_models}

    def _legacy_routes(self):
        return bool(self.routes and any(r.get("constraint_version") != "v3" for r in self.routes))

    def _require_v3(self):
        if self._legacy_routes():
            raise ValueError("旧规则工程只读，请先点击“转换并校核 v3”；原工程不会覆盖")

    @staticmethod
    def _require_valid_routes(routes):
        failed = [r["pipe_id"] for r in routes if not r.get("formal_valid") or not r.get("exportable")]
        if failed:
            raise ValueError("完整硬约束校核未通过（"+"、".join(failed)+"），原路线和编辑草稿保留")

    def _save_route_replacement(self, routes, folder):
        with self.lock:
            previous = self.routes, self.saved, self.result_project
            try:
                self.routes = routes
                self.save_project(folder)
            except Exception:
                self.routes, self.saved, self.result_project = previous
                raise

    def do_convert_v3(self, args):
        if self.stage != "edit" or not self._legacy_routes():
            raise ValueError("当前没有需要转换的旧规则工程")
        if getattr(self, "environment_dirty", False):
            raise ValueError("环境已变更，请返回模型与规格重新规划")
        from v3_geometry import preflight_config
        config = with_specs(self.config, {p.pipe_id: p.pipe_spec for p in self.config.pipes})
        preflight_config(config)
        models = self._load_collision_models(config, self.space_path)
        if any(p.pipe_id not in models for p in config.pipes):
            raise ValueError("缺少环境规划空间，无法转换复核；请返回模型与规格重新规划")
        pipes = {p.pipe_id: p for p in config.pipes}
        updated = [refresh_route(copy.deepcopy(r), pipes[r["pipe_id"]], hose_entry(r, pipes[r["pipe_id"]]),
                                 models[r["pipe_id"]]) for r in self.routes]
        for route in updated:
            route.pop("legacy_readonly", None)
        check_pairs(updated, config)
        self._require_valid_routes(updated)
        draft = copy.deepcopy(self._draft())
        for row in draft["pipes"]:
            pipe = pipes.get(row["pipe_id"])
            if pipe is not None:
                row["config"] = config_payload(RunConfig((pipe,)))["pipes"][0]
        with self.lock:
            previous = self.config, self.models_by_pipe, self.endpoint_draft
            try:
                self.config, self.models_by_pipe = config, models
                self.endpoint_draft = draft
                self._save_route_replacement(updated, OUTPUT / "sessions" / ("converted_v3_"+stamp()))
            except Exception:
                self.config, self.models_by_pipe, self.endpoint_draft = previous
                raise
        return {"message": "已生成独立 v3 工程并完成硬约束复核；原工程与输出保留。胶管半径现统一严格大于实际外径的 3 倍。"}

    def _load_collision_models(self, config, space_path):
        if not space_path:
            return {}
        from main2 import DualSectionModel, section_polygons
        space = read_json(space_path)
        space_file = Path(space_path).resolve()
        space_stat = space_file.stat()
        self._replan_space = None if space.get("meta", {}).get("is_checkpoint") else (
            (str(space_file), space_stat.st_size, space_stat.st_mtime_ns),
            {"ranges": space["ranges"]},
        )
        # Same sectional acceptance model as the planner. These are sampled
        # checks, never presented as a full native-CAD collision proof.
        sections = (section_polygons(space, "x", extra_clearance=0.),
                    section_polygons(space, "y", extra_clearance=0.))
        return {p.pipe_id: DualSectionModel(*sections, allow_hard=False,
            pipe_radius=p.planning_radius, required_clearance=p.required_clearance) for p in config.pipes}

    def _replan_space_key(self):
        from multi_pipeline import planning_space_cache_key
        if not self.space_path:
            raise ValueError("缺少规划空间，请先生成规划")
        path = Path(self.space_path)
        key = planning_space_cache_key(self.model_dir, self.config.pipes,
            component_rules=self._environment_rules(),
            planning_domain=self.config.metadata.get("planning_domain"))
        try:
            if path.is_file() and read_json(path.with_name("planning_space.cache.json")).get("cache_key") == key:
                meta = path.stat()
                return key, str(path.resolve()), meta.st_size, meta.st_mtime_ns
        except (OSError, ValueError):
            pass
        raise ValueError("环境、管路输入或规划空间已变更，请先重新生成规划；原路线和草稿保留")

    def do_configure(self, args):
        """Switch to input view while retaining the completed engineering result."""
        if self.stage == "edit" and self.routes:
            self.save_project(OUTPUT / "sessions" / ("before_replan_"+stamp()))
        self.stage = "configure"
        return {"message": "已返回模型与规格；已完成路线保留，可点击第 3 步继续微调与导出。"}

    def do_resume_result(self, args):
        # Importing new points/model invalidates the in-memory geometry, but the
        # last completed project still restores its own inputs and collision space.
        if self.routes:
            self.stage = "edit"
            return {"message": "已返回上次规划结果及其对应规格，无需重新规划。"}
        if not self.result_project:
            raise ValueError("尚无已完成的规划结果，请先生成规划")
        result = self.do_open_project({"path": self.result_project})
        result["message"] = "已恢复上次规划结果及其模型、端点和规格，无需重新规划。"
        return result

    def do_plan(self, args):
        if self.stage != "configure":
            raise ValueError("请先识别管路并选择规格")
        draft = self._input_draft(args)
        base_config = build_config(draft)
        mesh = self.models.snapshot()
        if mesh["status"] != "done" or not mesh["items"] or any(i["status"] != "ready" for i in mesh["items"]):
            raise ValueError("环境模型尚未完整读取，请等待模型加载完成")
        selected_ids = {p.pipe_id for p in base_config.pipes}
        selections = {p.pipe_id: args.get("specs", {}).get(p.pipe_id, p.pipe_spec) for p in base_config.pipes}
        edits = {key: value for key, value in args.get("parameters", {}).items() if key in selected_ids}
        config = with_specs(base_config, selections, edits)
        from v3_geometry import preflight_config
        preflight_config(config)
        for pipe in config.pipes:
            for entry in pipe.pipe_segments:
                if float(entry.get("hose_length_mm", 100)) < 100 or float(entry.get("min_length_mm", 100)) < 100:
                    raise ValueError("旧配置胶管不足 100 mm，请将胶管长度下限设为至少 100 后重新生成")
        for row in draft["pipes"]:
            pipe = next((p for p in config.pipes if p.pipe_id == row["pipe_id"]), None)
            if pipe is not None:
                row["pipe_spec"] = pipe.pipe_spec
                row["config"] = config_payload(RunConfig((pipe,)))["pipes"][0]
        effective_part_rules = self._environment_rules()
        reuse_space_json = None
        if self.space_path and not self.environment_dirty:
            candidate_space = Path(self.space_path)
            cache_manifest = candidate_space.with_name("planning_space.cache.json")
            if candidate_space.is_file() and cache_manifest.is_file():
                from multi_pipeline import planning_space_cache_key
                try:
                    cache_record = read_json(cache_manifest)
                    expected_key = planning_space_cache_key(self.model_dir, config.pipes,
                                                            component_rules=effective_part_rules,
                                                            planning_domain=config.metadata.get("planning_domain"))
                    if cache_record.get("cache_key") == expected_key:
                        reuse_space_json = candidate_space
                except (OSError, ValueError, KeyError):
                    # A stale or incomplete cache is safe to ignore; the worker
                    # will build a fresh planning space for this run.
                    reuse_space_json = None
        run_id = "ui_"+stamp()
        task_dir = OUTPUT / "jobs" / run_id
        write_json(task_dir / "config.json", config_payload(config))
        part_rules_path = task_dir / "part_rules.json"
        write_json(part_rules_path, effective_part_rules)
        run_dir = OUTPUT / "runs" / run_id
        log_path = task_dir / "planning.log"
        with log_path.open("w", encoding="utf-8") as log:
            command = [sys.executable, "-m", "pipe_ui.plan_worker",
                "--config", str(task_dir / "config.json"), "--model-dir", str(self.model_dir),
                "--output-root", str(OUTPUT / "runs"), "--run-id", run_id,
                "--part-rules", str(part_rules_path)]
            if reuse_space_json is not None:
                command.extend(["--reuse-space-json", str(reuse_space_json)])
            self.planning_process = subprocess.Popen(command,
                cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                env={**os.environ, "PYTHONUTF8": "1", "PYTHONUNBUFFERED": "1"},
                creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
            while self.planning_process.poll() is None:
                self.update_planning_progress(run_dir / "manifest.json")
                time.sleep(1)
            code = self.planning_process.returncode
        self.planning_process = None
        if code:
            raise RuntimeError(f"规划未完成（退出码 {code}），已保留日志：{log_path}")
        with self.lock:
            self.job["progress"] = {"message": "正在校核并保存最终路线", "completed": 0, "total": len(config.pipes)}
        self.update_planning_progress(run_dir / "manifest.json")
        routes = read_json(run_dir / "routes_engineered.json")["routes"]
        route_ids = [r.get("pipe_id") for r in routes]
        if len(route_ids) != len(selected_ids) or set(route_ids) != selected_ids:
            raise ValueError(f"规划结果与本次勾选的管路不一致。结果已保留：{run_dir}")
        if any(not r.get("segments") or r.get("diagnostic_only") for r in routes):
            raise ValueError(f"部分管路未生成可编辑工程曲线。结果已保留：{run_dir}。请检查失败原因。")
        space_path = str(reuse_space_json or run_dir / "planning_space.json")
        models_by_pipe = self._load_collision_models(config, space_path)
        lookup = {p.pipe_id: p for p in config.pipes}
        updated = [refresh_route(r, lookup[r["pipe_id"]], hose_entry(r, lookup[r["pipe_id"]]),
                    models_by_pipe[r["pipe_id"]]) for r in routes]
        check_pairs(updated, config)
        self._require_valid_routes(updated)
        self.config, self.routes, self.stage = config, updated, "edit"
        self.legacy_readonly = False
        self.endpoint_draft = draft
        self.space_path, self.models_by_pipe = space_path, models_by_pipe
        self.environment_dirty = False
        self._save_environment_rules()
        with self.lock:
            self.job["progress"] = {"message": "正在校核并保存最终路线", "completed": len(updated), "total": len(config.pipes)}
        write_json(run_dir / "material_costs.json", build_costs(updated, config, self.prices))
        self.save_project(OUTPUT / "sessions" / run_id)
        return {"message": "规划完成，已显示最终工程路线"}

    def update_planning_progress(self, manifest_path):
        """Show recorded planner progress; an incomplete file read is retried next poll."""
        try:
            manifest = read_json(manifest_path)
        except (FileNotFoundError, json.JSONDecodeError):
            return
        records = manifest.get("pipes", [])
        current = next((r["pipe_id"] for r in records if r["status"] == "running"), None)
        completed = sum(r["status"] == "completed" for r in records)
        message = f"正在规划 {current}" if current else ("正在汇总与校核路线" if records else "正在准备环境与规划空间")
        with self.lock:
            self.job["progress"] = {"message": message, "completed": completed,
                                    "total": manifest["pipe_count"]}

    def do_edit(self, args):
        self._require_v3()
        if getattr(self, "environment_dirty", False):
            raise ValueError("环境已变更，请重新生成规划后微调")
        if self.stage != "edit":
            raise ValueError("请先生成工程路线")
        pipe_id = args["pipe_id"]
        pipe = next(p for p in self.config.pipes if p.pipe_id == pipe_id)
        index = next(i for i,r in enumerate(self.routes) if r["pipe_id"] == pipe_id)
        updated = copy.deepcopy(self.routes)
        updated[index] = edit_route(updated[index], pipe, args["edit"], self.models_by_pipe.get(pipe_id))
        check_pairs(updated, self.config)
        # Commit only after all geometry operations finish. Failed edits cannot
        # leave a half-updated route, hose or stale other-pipe clearance report.
        self._require_valid_routes(updated)
        self._save_route_replacement(updated, OUTPUT / "sessions" / ("edit_"+stamp()))
        return {"message": "修改已应用，约束警告已更新"}

    def _candidate_view(self):
        candidate = getattr(self, "optimization_candidate", None)
        if not candidate:
            return None
        pipe = next(p for p in self.config.pipes if p.pipe_id == candidate["pipe_id"])
        return {"route": route_view(candidate, pipe), "report": candidate["optimization_report"],
                "source_edit": candidate.get("optimization_source_edit")}

    def do_optimize(self, args):
        self._require_v3()
        if self.stage != "edit" or getattr(self, "environment_dirty", False):
            raise ValueError("请先生成与当前环境对应的工程路线")
        route = next(r for r in self.routes if r["pipe_id"] == args["pipe_id"])
        pipe = next(p for p in self.config.pipes if p.pipe_id == args["pipe_id"])
        source_version = route_version(route)
        draft = args.get("edit")
        if draft is not None and draft.get("kind") != "batch":
            raise ValueError("全线重新规划只接收途径点草稿")
        def progress(message):
            with self.lock:
                self.job["progress"] = {"message": message}
        self.optimization_candidate = None
        started = time.perf_counter()
        progress("正在验证环境缓存")
        space_key = self._replan_space_key()
        model = self.models_by_pipe.get(pipe.pipe_id)
        if model is None:
            raise ValueError("缺少对应的环境校核数据，请重新生成规划")
        cached = getattr(self, "_replan_space", None)
        if cached is not None and cached[0] != space_key[1:]:
            raise ValueError("规划空间文件已变更，请重新打开工程或重新生成规划")
        if cached is None:
            space = read_json(self.space_path)
            if space.get("meta", {}).get("is_checkpoint"):
                raise ValueError("规划空间尚未构建完成")
            cached = self._replan_space = (space_key[1:], {"ranges": space["ranges"]})
        cache_seconds = time.perf_counter()-started
        candidate = replan_route(route, pipe, cached[1], model, self.routes, self.config,
                                 draft, self.cancel_optimization.is_set, progress)
        if self.cancel_optimization.is_set():
            raise ValueError("已取消全线重新规划，原路线和草稿保留")
        if self._replan_space_key() != space_key:
            raise ValueError("规划期间环境已变更，原路线和草稿保留")
        candidate["optimization_source_version"] = source_version
        candidate["optimization_source_edit"] = copy.deepcopy(draft)
        candidate["optimization_space_key"] = list(space_key)
        self.optimization_candidate = candidate
        report = candidate["optimization_report"]
        report.update(environment_cache_reused=True, cache_seconds=cache_seconds,
                      elapsed_seconds=time.perf_counter()-started)
        return {"message": f"全线候选已通过整管校核（{report['elapsed_seconds']:.1f} 秒）；请比较后接受或放弃"}

    def do_accept_optimization(self, args):
        self._require_v3()
        candidate = getattr(self, "optimization_candidate", None)
        if candidate is None or getattr(self, "environment_dirty", False):
            raise ValueError("没有可接受的优化候选")
        if list(self._replan_space_key()) != candidate["optimization_space_key"]:
            raise ValueError("规划环境已变更，请重新规划")
        current = next(r for r in self.routes if r["pipe_id"] == candidate["pipe_id"])
        if route_version(current) != candidate["optimization_source_version"]:
            raise ValueError("路线已改变，请重新优化")
        if args.get("edit") != candidate.get("optimization_source_edit"):
            raise ValueError("编辑草稿已改变，请重新优化；原路线和草稿保留")
        pipe = next(p for p in self.config.pipes if p.pipe_id == candidate["pipe_id"])
        checked = refresh_route(copy.deepcopy(candidate), pipe, hose_entry(candidate, pipe),
                                self.models_by_pipe.get(pipe.pipe_id))
        for key in ("optimization_source_edit", "optimization_space_key", "optimization_source_version"):
            checked.pop(key, None)
        updated = [copy.deepcopy(checked if r is current else r) for r in self.routes]
        check_pairs(updated, self.config)
        self._require_valid_routes(updated)
        if list(self._replan_space_key()) != candidate["optimization_space_key"]:
            raise ValueError("校核期间环境已变更，原路线和草稿保留")
        self._save_route_replacement(updated, OUTPUT / "sessions" / ("optimized_"+stamp()))
        self.optimization_candidate = None
        return {"message": "已接受重新规划的路线，并保存路线与成本清单"}

    def do_discard_optimization(self, args):
        self.optimization_candidate = None
        return {"message": "已放弃候选，原路线保留"}

    def do_prices(self, args):
        self.prices = validate_prices(args["prices"])
        write_json(OUTPUT / "prices.json", self.prices)
        if self.routes:
            self.save_project(OUTPUT / "sessions" / ("priced_"+stamp()))
        return {"message": "价格表已保存，已按当前路线生成新清单，历史清单保留"}

    def do_cost_export(self, args):
        if not self.routes:
            raise ValueError("请先生成路线")
        folder = self.save_project(OUTPUT / "exports" / ("cost_"+stamp()))
        file = folder / "材料与成本清单.xlsx"
        export_xlsx(build_costs(self.routes, self.config, self.prices), file)
        self.cost_download = file
        return {"message": "材料与成本清单已保存", "download": "/api/cost-download", "folder": str(folder)}

    def save_project(self, folder):
        folder = Path(folder)
        for route in self.routes:
            route["route_version"] = route_version(route)
        prices = getattr(self, "prices", default_prices())
        project = {"config": config_payload(self.config), "model_dir": str(self.model_dir),
                   "schema_version": "2.4" if self._legacy_routes() else "3.0",
                   "constraint_version": "legacy" if self._legacy_routes() else "v3",
                   "prices": copy.deepcopy(prices), "endpoint_draft": copy.deepcopy(self._draft()),
                   "point_source": self.point_source,
                   "part_rules": self._environment_rules() if hasattr(self, "models") else {},
                   "environment_signature": input_signature(self.model_dir),
                   "selected_part": getattr(self, "selected_part", None),
                   "space_path": self.space_path, "routes": self.routes,
                   "export_policy": "constraint_warnings_allowed"}
        write_json(folder / "ui_project.json", project)
        write_json(folder / "routes_engineered.json", {"routes": self.routes})
        write_json(folder / "material_costs.json", build_costs(self.routes, self.config, prices))
        self.saved = str(folder)
        self.result_project = str((folder / "ui_project.json").resolve())
        return folder

    def do_export(self, args):
        self._require_v3()
        if getattr(self, "environment_dirty", False):
            raise ValueError("环境零件或约束已变更，请重新生成规划")
        if not self.routes or any(not r.get("exportable") for r in self.routes):
            raise ValueError("存在缺少有效工程曲线的管路，不能生成 CATPart")
        from main4 import create_catia_part, safe_name
        folder = self.save_project(OUTPUT / "exports" / stamp())
        manifest = {"status": "running", "files": [], "warnings_allowed": True}
        try:
            for route in self.routes:
                output = folder / (safe_name(route["pipe_id"])+".CATPart")
                saved_path = create_catia_part(route, output, route["core_outer_radius"], True, False,
                                               allow_constraint_warnings=True)
                manifest["files"].append(str(saved_path))
            manifest["status"] = "completed"
        except Exception as exc:
            manifest.update(status="failed", error=str(exc))
            raise
        finally:
            write_json(folder / "export_manifest.json", manifest)
        return {"message": f"已导出 {len(manifest['files'])} 个 CATPart", "folder": str(folder)}

    def do_show_folder(self, args):
        if not self.saved:
            raise ValueError("尚无保存结果")
        os.startfile(self.saved)
        return {"message": "已打开结果目录"}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        if args and (str(args[0]).startswith("GET /api/job") or str(args[0]).startswith("GET /api/models")):
            return
        super().log_message(fmt, *args)

    def json(self, payload, status=200):
        data = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        app = self.server.app
        path = urlparse(self.path).path
        try:
            if path == "/api/state":
                return self.json(app.snapshot())
            if path == "/api/job":
                return self.json(app.job)
            if path == "/api/models":
                payload = app.models.snapshot()
                for item in payload["items"]:
                    item.update(app._part_rule(item["name"]))
                return self.json(payload)
            if path == "/api/cost-download":
                file = getattr(app, "cost_download", None)
            elif path.startswith("/api/model/"):
                file = app.models.mesh_path(path.rsplit("/", 1)[-1])
            else:
                file = STATIC / ("index.html" if path == "/" else path.lstrip("/"))
                if not file.resolve().is_relative_to(STATIC.resolve()):
                    file = None
            if file is None or not file.is_file():
                return self.json({"error": "文件不存在"}, 404)
            self.send_response(200)
            self.send_header("Content-Type", mimetypes.guess_type(str(file))[0] or "application/octet-stream")
            self.send_header("Content-Length", str(file.stat().st_size))
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            with file.open("rb") as stream:
                shutil.copyfileobj(stream, self.wfile)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:
            self.json({"error": str(exc)}, 500)

    def do_POST(self):
        app = self.server.app
        if self.headers.get("X-Workbench-Token") != app.token:
            return self.json({"error": "请求来源无效，请刷新工作台"}, 403)
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size < 16*1024*1024:
                raise ValueError("请求大小无效")
            args = json.loads(self.rfile.read(size))
            action = urlparse(self.path).path.removeprefix("/api/")
            if action == "cancel_optimization":
                app.cancel_optimization.set()
                return self.json({"message": "正在取消优化"})
            if action not in {"catia_sources", "import_catia", "choose_model", "choose_model_selection", "add_part", "update_part",
                              "update_part_rule", "open_project", "configure", "resume_result", "plan", "convert_v3",
                              "edit", "export", "show_folder", "reference_sources", "reference_import",
                              "update_draft", "save_draft", "optimize", "accept_optimization",
                              "discard_optimization", "prices", "cost_export"}:
                return self.json({"error": "未知操作"}, 404)
            self.json(app.submit(action, args), 202)
        except (ValueError, KeyError) as exc:
            self.json({"error": str(exc)}, 400)


def main():
    parser = argparse.ArgumentParser(description="空调管路建模工作台")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--points", type=Path)
    parser.add_argument("--model-dir", type=Path)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    # A new session starts empty; historical inputs require an explicit choice.
    app = Workbench(args.config, args.points, args.model_dir)
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.app = app
    url = f"http://127.0.0.1:{args.port}"
    print(f"空调管路工作台：{url}", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    finally:
        app.models.close()
        if app.planning_process is not None and app.planning_process.poll() is None:
            app.planning_process.terminate()
        app.executor.shutdown(wait=False, cancel_futures=True)
        server.server_close()


if __name__ == "__main__":
    main()
