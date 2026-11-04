param(
    [int]$Port = 5057,
    [switch]$Autoplay,
    [switch]$ScreenedClearance,
    [switch]$RollingStraight,
    [switch]$Once,
    [switch]$RollingCurve
)
$ErrorActionPreference = 'Stop'
if ($RollingStraight -and $RollingCurve) { throw 'Choose a single rolling mode.' }
$repoRoot = Split-Path -Parent $PSScriptRoot
$python = Join-Path $repoRoot '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $python)) { throw 'Create the documented Python 3.11 environment first.' }
$arguments = @('-m', 'visualization', 'serve', '--live-mission', 'forest_l2_medium', '--port', $Port)
if ($Autoplay) { $arguments += '--autoplay' }
if ($ScreenedClearance) { $arguments += '--screened-clearance' }
if ($RollingStraight) { $arguments += '--rolling-straight' }
if ($RollingCurve) { $arguments += '--rolling-curve' }
if ($Once) { $arguments += '--once' }
$threadVariables = @('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')
$previousThreads = @{}
foreach ($name in $threadVariables) {
    $previousThreads[$name] = [Environment]::GetEnvironmentVariable($name, 'Process')
    [Environment]::SetEnvironmentVariable($name, '1', 'Process')
}
Push-Location -LiteralPath $repoRoot
try { & $python @arguments }
finally {
    Pop-Location
    foreach ($name in $threadVariables) {
        [Environment]::SetEnvironmentVariable($name, $previousThreads[$name], 'Process')
    }
}
