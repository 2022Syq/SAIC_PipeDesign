"""Run OCC/planning outside the HTTP process so native CAD reads cannot freeze it."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import settings
from multi_pipeline import run_multi_pipe


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--model-dir", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--reuse-space-json", type=Path)
    parser.add_argument("--part-rules", type=Path)
    args = parser.parse_args()
    settings.BASE_STEP_DIR = args.model_dir
    settings.ENVIRONMENT_CACHE_DIR = args.output_root.parent / "environment_cache"
    if args.part_rules:
        settings.SPECIAL_COMPONENT_RULES = json.loads(args.part_rules.read_text(encoding="utf-8"))
    result = run_multi_pipe(args.config, output_root=args.output_root, run_id=args.run_id,
                           skip_catia=True, write_html=False,
                           reuse_space_json=args.reuse_space_json)
    from pipe_config import load_run_config
    from .costing import build_costs, default_prices
    report = build_costs(result["routes"], load_run_config(args.config), default_prices())
    (result["run_dir"] / "material_costs.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


if __name__ == "__main__":
    main()
