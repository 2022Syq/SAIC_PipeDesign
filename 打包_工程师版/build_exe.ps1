param(
    [string]$Python = "D:\Miniforge3\envs\occ\python.exe",
    [switch]$SkipCadData,
    [switch]$SkipExamplePoints,
    [string]$PublishFolder = "发布_v3.52"
)

$ErrorActionPreference = "Stop"
$packageRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$projectRoot = Split-Path -Parent $packageRoot
$spec = Join-Path $packageRoot "管路工作台.spec"
$buildRoot = Join-Path $packageRoot "构建临时"
$publishRoot = Join-Path $packageRoot $PublishFolder
$publishApp = Join-Path $publishRoot "管路工作台"

# Resolve cleanup targets before any recursive removal. Output stays inside
# this packaging directory, never the source workspace or a user CAD folder.
$packagePrefix = [IO.Path]::GetFullPath($packageRoot).TrimEnd('\') + '\'
foreach ($target in @($buildRoot, $publishRoot)) {
    $resolved = [IO.Path]::GetFullPath($target)
    if (-not $resolved.StartsWith($packagePrefix, [StringComparison]::OrdinalIgnoreCase)) {
        throw "构建输出必须位于打包目录内：$resolved"
    }
}

if (-not (Test-Path -LiteralPath $Python)) {
    throw "找不到 OCC Python：$Python。请用 -Python 指定实际解释器。"
}

$pythonRoot = Split-Path -Parent (Resolve-Path -LiteralPath $Python).Path
$previousPath = $env:PATH
$env:PATH = "$pythonRoot\Library\bin;$pythonRoot;$pythonRoot\Scripts;$previousPath"
try {
& $Python -c "import OCC, numpy as np, shapely, matplotlib, win32com, pycatia, openpyxl; assert np.array_equal(np.eye(4) @ np.eye(4), np.eye(4)); print('依赖及 NumPy 矩阵计算检查通过')"
if ($LASTEXITCODE -ne 0) { throw "OCC Python 的项目依赖检查失败。" }

& $Python -m pip install "pyinstaller>=6.16,<7"
if ($LASTEXITCODE -ne 0) { throw "PyInstaller 安装失败。" }

if (Test-Path -LiteralPath $buildRoot) {
    Remove-Item -LiteralPath $buildRoot -Recurse -Force
}
if (Test-Path -LiteralPath $publishRoot) {
    Remove-Item -LiteralPath $publishRoot -Recurse -Force
}
New-Item -ItemType Directory -Path $publishRoot -Force | Out-Null

& $Python -m PyInstaller --noconfirm --clean --distpath $publishRoot --workpath $buildRoot $spec
if ($LASTEXITCODE -ne 0) { throw "PyInstaller 构建失败。" }

# Keep the MKL core used by the frozen NumPy build. These optional groups are
# not needed by this workbench and were removed successfully in isolated
# worker checks: vector math, MPI/ScaLAPACK, and distributed CDFT support.
$optionalMklPatterns = @("mkl_vml_*.dll", "mkl_blacs_*.dll", "mkl_scalapack_*.dll", "mkl_cdft_core*.dll")
foreach ($pattern in $optionalMklPatterns) {
    $files = Get-ChildItem -LiteralPath (Join-Path $publishApp "_internal") -Recurse -File -Filter $pattern -ErrorAction SilentlyContinue
    if ($files) {
        $files | Remove-Item -Force
    }
}

# Keep editable project data outside the frozen _internal directory.
$dataDirs = @("base", "upload", "outputs", "pipe_ui")
foreach ($dir in $dataDirs) {
    New-Item -ItemType Directory -Path (Join-Path $publishApp $dir) -Force | Out-Null
}
Copy-Item -LiteralPath (Join-Path $projectRoot "pipe_ui\static") -Destination (Join-Path $publishApp "pipe_ui") -Recurse -Force

# v3.1 ships the finalized small case as one complete, unchanged directory.
# SkipCadData only skips the older base dataset; it does not omit this case.
if ($PublishFolder -in @("发布_v3.1", "发布_v3.2", "发布_v3.4", "发布_v3.41", "发布_v3.5", "发布_v3.52")) {
    $caseSource = Join-Path $projectRoot "model\v3.1_九球案例"
    if (Test-Path -LiteralPath $caseSource -PathType Container) {
        $caseModelRoot = Join-Path $publishApp "model"
        New-Item -ItemType Directory -Path $caseModelRoot -Force | Out-Null
        Copy-Item -LiteralPath $caseSource -Destination $caseModelRoot -Recurse -Force
    }
}

if (-not $SkipCadData) {
    $baseSource = Join-Path $projectRoot "base"
    if (Test-Path -LiteralPath $baseSource) {
        Copy-Item -Path (Join-Path $baseSource "*") -Destination (Join-Path $publishApp "base") -Recurse -Force
    }
}

$outputPath = Join-Path $publishApp "outputs"
foreach ($name in $(if ($SkipExamplePoints) { @() } else { @("multi_pipe_config_20261010.json", "measured_points_20261010.json") })) {
    $source = Join-Path $projectRoot ("outputs\" + $name)
    if (Test-Path -LiteralPath $source) {
        Copy-Item -LiteralPath $source -Destination $outputPath -Force
    }
}

@("工程师可把新的 IGS/STEP/STL 输入放入 base；CATIA 导入会在 upload/base 中生成本地文件。", "发布包由根目录源码构建，源码和现有 outputs 不会被修改。") |
    Set-Content -LiteralPath (Join-Path $publishApp "base\使用说明.txt") -Encoding UTF8
@("请将待转换的 CATPart/CATProduct 放在此目录，或直接在工作台选择环境模型。", "需要 CATIA 时，工程师电脑仍须安装 CATIA。") |
    Set-Content -LiteralPath (Join-Path $publishApp "upload\使用说明.txt") -Encoding UTF8

if (-not $SkipExamplePoints) {
    & $Python (Join-Path $packageRoot "prepare_v24_examples.py") $outputPath
    if ($LASTEXITCODE -ne 0) { throw "历史示例输入准备失败。" }
}

$readme = Join-Path $packageRoot "发布说明.md"
if (Test-Path -LiteralPath $readme) {
    Copy-Item -LiteralPath $readme -Destination (Join-Path $publishApp "发布说明.md") -Force
}
foreach ($guideName in @("使用说明.md")) {
    $versionGuide = Join-Path $packageRoot $guideName
    if (Test-Path -LiteralPath $versionGuide) {
        Copy-Item -LiteralPath $versionGuide -Destination (Join-Path $publishApp $guideName) -Force
    }
}
$docDestination = Join-Path $publishApp "doc"
New-Item -ItemType Directory -Path $docDestination -Force | Out-Null
foreach ($recordName in @("项目技术说明.md", "版本与变更记录.md", "项目清理记录.md", "v3_工艺约束补充与判定清单.md", "v3_实施与验证记录.md", "v3.1_实施与决策日志.md", "v3.2_决策与实施规划.md", "v3.4_胶管规划.md", "v3.41_胶管选位与验证.md", "v3.5_规划性能与方向点验证.md", "v3.52_胶管承弯与九球复验.md")) {
    $sourceRecord = Join-Path $projectRoot ("doc\" + $recordName)
    $content = [IO.File]::ReadAllText($sourceRecord).Replace("../打包_工程师版/使用说明.md", "../使用说明.md")
    [IO.File]::WriteAllText((Join-Path $docDestination $recordName), $content, [Text.UTF8Encoding]::new($false))
}
foreach ($referenceName in @("SAAA工艺要求-20260706.xlsx", "管路路径布置工艺约束纪要.docx")) {
    $reference = Join-Path $projectRoot ("doc\" + $referenceName)
    if (Test-Path -LiteralPath $reference) {
        Copy-Item -LiteralPath $reference -Destination $docDestination -Force
    }
}

# Keep only the reviewable publish directory; PyInstaller's intermediate
# analysis files are disposable and are recreated on the next build.
if (Test-Path -LiteralPath $buildRoot) {
    Remove-Item -LiteralPath $buildRoot -Recurse -Force
}

Write-Host "发布完成：$publishApp"
} finally {
    $env:PATH = $previousPath
}
