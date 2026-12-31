param(
    [Parameter(Mandatory=$true)][string]$KspDir,
    [switch]$Test,
    [string]$PreviousFar,
    [string]$VesselState
)
$ErrorActionPreference = 'Stop'
$KspDir = (Resolve-Path -LiteralPath $KspDir).Path
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
$vs = & $vswhere -latest -products * -requires Microsoft.Component.MSBuild -property installationPath
if (!$vs) { throw 'Visual Studio Build Tools with MSBuild and .NET 4.8.1 targeting pack required.' }
$msbuild = Join-Path $vs 'MSBuild\Current\Bin\MSBuild.exe'
$csc = Join-Path $vs 'MSBuild\Current\Bin\Roslyn\csc.exe'
$project = Join-Path $PSScriptRoot 'FerramAerospaceResearch\FerramAerospaceResearch.csproj'
& $msbuild $project '/p:Configuration=Release' '/p:TargetFrameworkVersion=v4.8.1' "/p:SolutionDir=$PSScriptRoot/" "/p:KSP_DIR_BUILD=$KspDir" '/p:PostBuildEvent=' /m:4 /nologo /v:minimal
if ($LASTEXITCODE -ne 0) { throw 'FAR compilation failed.' }
$out = Join-Path $PSScriptRoot 'bin\Release'
if ($Test) {
    & "$PSScriptRoot\tests\voxel-export-snapshot\Run-Tests.ps1" -BuildDirectory $out -Csc $csc
    if ($PreviousFar -and $VesselState) {
        $cecil = Join-Path $KspDir 'KSP_x64_Data\Managed\Mono.Cecil.dll'
        Copy-Item -LiteralPath $cecil -Destination $out -Force
        & $csc /nologo /target:exe "/out:$out\WingFixedNativeTests.exe" "/reference:$cecil" "$PSScriptRoot\tests\WingFixedNativeTests.cs"
        if ($LASTEXITCODE -ne 0) { throw 'Native export test compilation failed.' }
        & "$out\WingFixedNativeTests.exe" "$out\FerramAerospaceResearch.dll" $PreviousFar $VesselState
        if ($LASTEXITCODE -ne 0) { throw 'WingFixed regression failed.' }
    }
}
