"""PyInstaller entry point for the engineer-facing workbench package.

The source project launches two helper processes with ``sys.executable -m``.
When frozen, this executable receives those module arguments again and routes
them to the corresponding module entry point.  The original project files are
left unchanged; this adapter only belongs to the publishable package.
"""
from __future__ import annotations

import sys
from pathlib import Path


def bundle_root() -> Path:
    """Return the writable directory containing the published executable."""
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parents[1]


def configure_runtime(root: Path) -> None:
    """Redirect project-relative data paths to the publish directory."""
    import settings

    root = root.resolve()
    settings.PROJECT_DIR = root
    settings.OUTPUT_DIR = root / "outputs"
    settings.BASE_STEP_DIR = root / "base"
    settings.UPLOAD_DIR = root / "upload"
    settings.SPACE_JSON = settings.OUTPUT_DIR / "planning_space.json"
    settings.SPACE_CHECKPOINT_JSON = settings.OUTPUT_DIR / "planning_space_checkpoint.json"
    settings.SPACE_HTML = settings.OUTPUT_DIR / "planning_space.html"
    settings.BIDIR_RESULT_JSON = settings.OUTPUT_DIR / "route_bidirectional.json"
    settings.BIDIR_HTML = settings.OUTPUT_DIR / "route_bidirectional.html"
    settings.BIDIR_DISTANCE_PNG = settings.OUTPUT_DIR / "route_bidirectional_distance.png"
    settings.ENGINEERING_RESULT_JSON = settings.OUTPUT_DIR / "route_engineered.json"
    settings.ENGINEERING_HTML = settings.OUTPUT_DIR / "route_engineered.html"


def run_module(module_name: str) -> int:
    """Run a worker module in this same frozen executable."""
    if module_name == "pipe_ui.models":
        from pipe_ui.models import main
    elif module_name == "pipe_ui.plan_worker":
        from pipe_ui.plan_worker import main
    else:  # pragma: no cover - guarded by dispatch below.
        raise ValueError(f"不支持的后台模块：{module_name}")
    result = main()
    return int(result) if isinstance(result, int) else 0


def run_app(root: Path) -> int:
    """Start the normal workbench HTTP service."""
    import pipe_ui.app as app

    # The frozen Python modules live under _internal, while editable data and
    # the static UI are deliberately kept beside the executable.
    app.ROOT = root
    app.STATIC = root / "pipe_ui" / "static"
    app.OUTPUT = root / "outputs" / "ui"
    return int(app.main() or 0)


def main() -> int:
    root = bundle_root()
    configure_runtime(root)
    args = sys.argv[1:]
    if len(args) >= 2 and args[0] == "-m" and args[1] in {"pipe_ui.models", "pipe_ui.plan_worker"}:
        # app.py/models.py use ``sys.executable -m module`` for helper
        # processes.  The module marker is for this dispatcher, not for the
        # worker's own argparse parser.
        sys.argv = [sys.argv[0], *args[2:]]
        return run_module(args[1])
    return run_app(root)


if __name__ == "__main__":
    # Frozen Windows workers must be dispatched before the UI parses arguments.
    from multiprocessing import freeze_support
    freeze_support()
    raise SystemExit(main())
