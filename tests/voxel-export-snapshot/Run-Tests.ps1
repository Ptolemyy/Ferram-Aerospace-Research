param(
    [Parameter(Mandatory=$true)][string]$BuildDirectory,
    [Parameter(Mandatory=$true)][string]$Csc
)
$ErrorActionPreference = 'Stop'
$buildPath = (Resolve-Path -LiteralPath $BuildDirectory).Path
$dll = Join-Path $buildPath 'FerramAerospaceResearch.dll'
& $Csc /nologo /target:exe "/out:$buildPath/SnapshotTests.exe" "/reference:$buildPath/UnityEngine.CoreModule.dll" "$PSScriptRoot/SnapshotTests.cs"
if ($LASTEXITCODE -ne 0) { throw 'Snapshot test compilation failed.' }
& "$buildPath/SnapshotTests.exe" $dll
if ($LASTEXITCODE -ne 0) { throw 'Snapshot regression failed.' }
& $Csc /nologo /target:exe "/out:$buildPath/VerifyExport.exe" '/reference:C:/Windows/Microsoft.NET/Framework64/v4.0.30319/System.Web.Extensions.dll' "$PSScriptRoot/VerifyExport.cs"
if ($LASTEXITCODE -ne 0) { throw 'Writer test compilation failed.' }
& "$buildPath/VerifyExport.exe" $dll "$buildPath/snapshot-export-test.json"
if ($LASTEXITCODE -ne 0) { throw 'JSON regression failed.' }
