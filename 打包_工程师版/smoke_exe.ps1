param([string]$PublishFolder = "发布_v3.52")

$ErrorActionPreference = "Stop"
$exe = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot "$PublishFolder\管路工作台\管路工作台.exe")).Path
$out = Join-Path $PSScriptRoot "smoke.out"
$err = Join-Path $PSScriptRoot "smoke.err"
Remove-Item -LiteralPath $out,$err -ErrorAction SilentlyContinue
$process = Start-Process -FilePath $exe -ArgumentList @("--no-browser", "--port", "18765") -WorkingDirectory (Split-Path $exe) -RedirectStandardOutput $out -RedirectStandardError $err -PassThru -WindowStyle Hidden
Start-Sleep -Seconds 8
try {
    $response = Invoke-WebRequest -UseBasicParsing -Uri "http://127.0.0.1:18765/api/state" -TimeoutSec 5
    Write-Output ("HTTP=" + $response.StatusCode)
    $state = $response.Content | ConvertFrom-Json
    Write-Output ("stage={0}; pipes={1}" -f $state.stage, @($state.pipes).Count)
} finally {
    if (-not $process.HasExited) { Stop-Process -Id $process.Id -Force }
    Write-Output "STDOUT:"
    if (Test-Path -LiteralPath $out) { Get-Content -LiteralPath $out }
    Write-Output "STDERR:"
    if (Test-Path -LiteralPath $err) { Get-Content -LiteralPath $err }
}
