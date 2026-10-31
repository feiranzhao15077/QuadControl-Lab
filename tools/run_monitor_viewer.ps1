param(
    [string]$Source,
    [int]$Port = 5057,
    [double]$PlaybackRate = 1.0,
    [switch]$Autoplay,
    [switch]$Once
)
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
if (-not $Source) {
    $summaryPath = Join-Path $repoRoot 'results\autonomy\heading_shadow_rebuild_summary.json'
    $summary = Get-Content -LiteralPath $summaryPath -Raw | ConvertFrom-Json
    $case = $summary.results | Where-Object { $_.id -eq 'short_no_request' } | Select-Object -First 1
    $Source = Join-Path (Split-Path -Parent $case.physical_manifest) 'trajectory.csv'
}
if (-not (Test-Path -LiteralPath $Source)) {
    throw 'Recording not found. Pass -Source with an original completed flight trajectory.csv.'
}
$options = @{ Source = $Source; Port = $Port; PlaybackRate = $PlaybackRate; MonitorRecompute = $true }
if ($Autoplay) { $options.Autoplay = $true }
if ($Once) { $options.Once = $true }
$threadVariables = @('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')
$previousThreads = @{}
foreach ($name in $threadVariables) {
    $previousThreads[$name] = [Environment]::GetEnvironmentVariable($name, 'Process')
    [Environment]::SetEnvironmentVariable($name, '1', 'Process')
}
try { & (Join-Path $PSScriptRoot 'run_viewer.ps1') @options }
finally {
    foreach ($name in $threadVariables) {
        [Environment]::SetEnvironmentVariable($name, $previousThreads[$name], 'Process')
    }
}
