param([string]$UnityEditor = 'E:\Unity\Editor\6000.3.15f1\Editor\Unity.exe')
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
$projectPath = Join-Path $repoRoot 'unity\QuadControlViewer'
$logName = 'unity-initialize-' + (Get-Date -Format 'yyyyMMdd-HHmmss') + '-' + [guid]::NewGuid().ToString('N') + '.log'
$logPath = Join-Path $repoRoot ('.local\' + $logName)
New-Item -ItemType Directory -Path (Split-Path -Parent $logPath) -Force | Out-Null
$arguments = @('-batchmode','-projectPath',$projectPath,'-executeMethod',
    'QuadControl.Viewer.Editor.ViewerBuild.InitializeProject','-quit','-logFile',$logPath)
$process = Start-Process -FilePath $UnityEditor -ArgumentList $arguments -WindowStyle Hidden -PassThru
$process.WaitForExit()
if ($process.ExitCode -ne 0) {
    Get-Content -LiteralPath $logPath -Tail 12
    throw ('Unity initialization failed with exit code ' + $process.ExitCode)
}
Write-Output ('Viewer scene ready: ' + (Join-Path $projectPath 'Assets\Scenes\Viewer.unity'))
