param([string]$EditorData = 'E:\Unity\Editor\6000.3.15f1\Editor\Data')
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
Push-Location -LiteralPath $repoRoot
try {
    New-Item -ItemType Directory -Path '.local' -Force | Out-Null
    $compiler = Join-Path $EditorData 'DotNetSdkRoslyn\csc.dll'
    $runtime = Join-Path $EditorData 'NetCoreRuntime\dotnet.exe'
    $references = @(Get-ChildItem -LiteralPath (Join-Path $EditorData 'NetStandard\ref\2.1.0') -Filter '*.dll' | Select-Object -ExpandProperty FullName)
    $references += @(Get-ChildItem -LiteralPath (Join-Path $EditorData 'Managed\UnityEngine') -Filter '*.dll' | Select-Object -ExpandProperty FullName)
    $sources = Get-ChildItem -LiteralPath 'unity\QuadControlViewer\Assets' -Filter '*.cs' -Recurse | Select-Object -ExpandProperty FullName
    $response = @('/nologo','/target:library','/out:.local/QuadControl.Viewer.Static.dll','/langversion:latest','/nostdlib+')
    $response += $references | ForEach-Object { '/reference:"' + $_ + '"' }
    $response += $sources | ForEach-Object { '"' + $_ + '"' }
    Set-Content -LiteralPath '.local\viewer-static.rsp' -Value $response
    & $runtime $compiler '@.local/viewer-static.rsp'
    if ($LASTEXITCODE -ne 0) { throw 'Viewer static compilation failed' }
    $framework = Join-Path $EditorData 'UnityReferenceAssemblies\unity-4.8-api'
    $response = @('/nologo','/target:exe','/out:.local/ViewerContractCheck.exe','/nostdlib+')
    $response += @('mscorlib.dll','System.dll','System.Core.dll','System.Web.Extensions.dll') | ForEach-Object { '/reference:"' + (Join-Path $framework $_) + '"' }
    $response += @('unity/QuadControlViewer/Assets/Scripts/DisplayContract.cs','tools/ViewerContractCheck.cs')
    Set-Content -LiteralPath '.local\viewer-contract.rsp' -Value $response
    & $runtime $compiler '@.local/viewer-contract.rsp'
    if ($LASTEXITCODE -ne 0) { throw 'Managed contract compilation failed' }
    & (Join-Path $EditorData 'MonoBleedingEdge\bin\mono.exe') '.local/ViewerContractCheck.exe' 'unity/QuadControlViewer/Assets/Resources/Viewer/DefaultReplay.bytes'
    if ($LASTEXITCODE -ne 0) { throw 'Managed viewer contracts failed' }
    Write-Output 'C# source/API checks passed; Unity import, rendering and play mode still require the Editor.'
} finally { Pop-Location }
