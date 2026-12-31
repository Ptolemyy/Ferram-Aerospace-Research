# Native standalone WingFixed export

Implemented in the desktop FAR source on 2026-11-23:

- `FARGUI/FARFlightGUI/FlightGUI.cs`: independent `Flight WingFixed -> JSON` button.
- `FARAeroComponents/FARVesselAero.cs`: `ExportFlightWingFixedJson`, writes only WingFixed through FAR's usual export naming/path.
- `FARAeroComponents/FlightWingFixedExport.cs`: reads current SEP FAR geometry, explicit hinge/pivot/sign and rigidbody COM inertias. No voxel file parsing, voxel rebuild request or KrpcVesselState dependency.
- `StaticAnalysisGraphGUI.BuildCanonicalExportFrame` is internal so the new exporter can reuse the existing FAR canonical coordinate convention. It does not call the FinFixed writer or its grid-fin classification.

The corresponding local offline FARC loader accepts standalone WingFixed; provide the separately exported VoxelFixed in the model configuration. Existing VoxelFixed and FinFixed export methods are unchanged.

From the source root on Windows, run `.\build-flight.ps1 -KspDir "C:\Games\Kerbal Space Program" -Test`. See [flight build notes](../FLIGHT.md).

`WingFixedNativeTests.cs` uses Mono.Cecil to inspect the actual built DLL: native menu/writer present, no automatic voxel workflow, existing exporters preserved, and old VesselState menu addon absent. Existing voxel-export snapshot tests remain applicable. Runtime capture still requires KSP; offline tests do not claim a successful in-game click.
