# -*- mode: python ; coding: utf-8 -*-
"""PyInstaller one-folder build for the engineer workbench."""
from pathlib import Path
import sys

from PyInstaller.utils.hooks import collect_all


SPEC_DIR = Path(SPEC).resolve().parent
PROJECT_ROOT = SPEC_DIR.parent

# Only the CAD reader/mesher modules used by the workbench are hidden imports.
# collect_all("OCC") also bundles unused display and WebGL wrappers.
occ_datas, occ_binaries, occ_hidden = [], [], [
    "OCC",
    "OCC.Core",
    "OCC.Core.IFSelect",
    "OCC.Core.STEPControl",
    "OCC.Core.IGESControl",
    "OCC.Core.BRep",
    "OCC.Core.BRepMesh",
    "OCC.Core.TopAbs",
    "OCC.Core.TopExp",
    "OCC.Core.TopLoc",
]
pycatia_datas, pycatia_binaries, pycatia_hidden = collect_all("pycatia")
hiddenimports = sorted(set(
    occ_hidden
    + pycatia_hidden
    + [
        "pipe_ui.app",
        "pipe_ui.engineering",
        "pipe_ui.geometry",
        "pipe_ui.models",
        "pipe_ui.plan_worker",
        "pipe_ui.models",
        "pythoncom",
        "pywintypes",
        "tkinter",
        "tkinter.filedialog",
    ]
))

datas = [
    (str(PROJECT_ROOT / "pipe_ui" / "static"), "pipe_ui/static"),
    *occ_datas,
    *pycatia_datas,
]
binaries = [*occ_binaries, *pycatia_binaries]

# pythonocc's extension modules depend on the OpenCascade DLLs in the
# conda environment's Library/bin directory.  PyInstaller can see the .pyd
# files but cannot infer this sibling DLL directory on every machine.
conda_bin = Path(sys.prefix) / "Library" / "bin"
runtime_patterns = ("T*.dll", "freetype.dll", "tbb*.dll", "zlib*.dll")
for pattern in runtime_patterns:
    binaries.extend((str(path), ".") for path in sorted(conda_bin.glob(pattern)))

a = Analysis(
    [str(SPEC_DIR / "launcher.py")],
    pathex=[str(PROJECT_ROOT)],
    binaries=binaries,
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz,
    a.scripts,
    [],
    name="管路工作台",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=True,
    exclude_binaries=True,
)
coll = COLLECT(
    exe,
    a.binaries,
    a.zipfiles,
    a.datas,
    strip=False,
    upx=False,
    name="管路工作台",
)
