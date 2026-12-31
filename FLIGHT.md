# FAR flight exports

Based on KSPModStewards revision `c769cbd3`. The branch contains the local aerodynamic sweep, KRE grid fin direct control, captured voxel geometry and separate flight export actions. The embedded upstream plugin binaries predate these changes. Build from this branch before installing.

## Windows build

Install Visual Studio Build Tools with the .NET Framework 4.8.1 targeting pack. Select a KSP 1.12.5 directory containing ModularFlightIntegrator and KSPBurst. Run Windows PowerShell in the source root.

```powershell
$ksp = 'C:\Games\Kerbal Space Program'
.\build-flight.ps1 -KspDir $ksp -Test
```

The script skips packaging, builds into `bin/Release`, and runs the snapshot and JSON tests with `-Test`. To compare exporter behavior across revisions, also provide `-PreviousFar` pointing to the build immediately preceding the standalone WingFixed change and `-VesselState` pointing to the 2.18.2 service assembly.

## Installing on a machine with FAR

Close KSP and back up `GameData/FerramAerospaceResearch` outside the game. Copy the three built assemblies `FerramAerospaceResearch.dll`, `FerramAerospaceResearch.Base.dll` and `ferramGraph.dll` into its `Plugins` subdirectory. Copy the fork's `FerramAerospaceResearch.cfg` and four localization files to the corresponding mod paths. Leave the existing plugin dependencies in place. Restore the backup to roll back. Never copy the complete build directory into the game.

[WingFixed notes](tests/WINGFIXED-NATIVE.md) · [Voxel snapshot tests](tests/voxel-export-snapshot/README.md)
