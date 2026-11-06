param(
    [int]$Port = 5057,
    [switch]$Autoplay,
    [switch]$ScreenedClearance,
    [switch]$RollingStraight,
    [switch]$Once,
    [switch]$RollingCurve,
    [switch]$CurveSpeed100,
    [switch]$PreparedStateImu,
    [switch]$ReuseDepthCrosses,
    [switch]$PreparedInertia,
    [switch]$AsyncRolling
)
$ErrorActionPreference = 'Stop'
if ($PreparedStateImu -and -not $CurveSpeed100) { throw 'PreparedStateImu requires CurveSpeed100.' }
if ($ReuseDepthCrosses -and -not $CurveSpeed100) { throw 'ReuseDepthCrosses requires CurveSpeed100.' }
if ($PreparedInertia -and -not $CurveSpeed100) { throw 'PreparedInertia requires CurveSpeed100.' }
if ($AsyncRolling -and -not $CurveSpeed100) { throw 'AsyncRolling requires CurveSpeed100.' }
if (([int]$RollingStraight.IsPresent + [int]$RollingCurve.IsPresent + [int]$CurveSpeed100.IsPresent) -gt 1) { throw 'Choose a single rolling mode.' }
$repoRoot = Split-Path -Parent $PSScriptRoot
$python = Join-Path $repoRoot '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $python)) { throw 'Create the documented Python 3.11 environment first.' }
$caseId = if ($CurveSpeed100) { 'forest_l1_medium' } else { 'forest_l2_medium' }
$arguments = @('-m', 'visualization', 'serve', '--live-mission', $caseId, '--port', $Port)
if ($Autoplay) { $arguments += '--autoplay' }
if ($ScreenedClearance) { $arguments += '--screened-clearance' }
if ($RollingStraight) { $arguments += '--rolling-straight' }
if ($RollingCurve) { $arguments += '--rolling-curve' }
if ($CurveSpeed100) { $arguments += '--curve-speed-100' }
if ($PreparedStateImu) { $arguments += '--prepared-state-imu' }
if ($ReuseDepthCrosses) { $arguments += '--reuse-depth-crosses' }
if ($PreparedInertia) { $arguments += '--prepared-inertia' }
if ($AsyncRolling) { $arguments += '--async-rolling' }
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
