param(
    [switch]$Live,
    [switch]$Autoplay,
    [switch]$AttitudeStep,
    [switch]$Once,
    [switch]$MonitorRecompute,
    [double]$PlaybackRate = 1.0,
    [string]$Source,
    [int]$Port = 5057,
    [double]$Duration = 10.0
)
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
$python = Join-Path $repoRoot '.venv\Scripts\python.exe'
if (-not (Test-Path -LiteralPath $python)) { throw 'Create the documented Python 3.11 environment first.' }
$arguments = @('-m','visualization','serve','--port',$Port,'--duration',$Duration)
if (-not $Live) {
    if (-not $Source) { $Source = Join-Path $repoRoot 'results\phase6_baseline\attitude_step\timeseries.csv' }
    $arguments += @('--source',$Source)
}
if ($Autoplay) { $arguments += '--autoplay' }
if ($AttitudeStep) { $arguments += '--attitude-step' }
if ($Once) { $arguments += '--once' }
if ($MonitorRecompute) { $arguments += '--monitor-recompute' }
if ($PlaybackRate -ne 1.0) { $arguments += @('--playback-rate',$PlaybackRate) }
Push-Location -LiteralPath $repoRoot
try { & $python @arguments } finally { Pop-Location }
