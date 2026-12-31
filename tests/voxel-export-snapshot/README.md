# Flight VoxelFixed snapshot regressions

Run `Run-Tests.ps1 -BuildDirectory <Release output> -Csc <Roslyn csc.exe>` on Windows with .NET Framework 4.x.
The build directory must contain FAR and its copied managed Unity/KSP dependencies.

These tests load the actual compiled FAR DLL. They cover common world translation/rotation, rejection of relative flex/rotation and NaN, frozen section export without live Part/Transform objects, missing captured parts, compatibility with FAR's part-local section merge, complete JSON with null ordinary-part hinge axes, preserved grid-fin axes, and snapshot metadata.

Unity's scene and physics loop are not available in this console harness. In-game acceptance is still required:

1. Export a separated, settled craft twice with different common attitudes/positions and compare canonical sections and independent predicted loads.
2. Export while the whole craft rotates rigidly: grid, cross-sections, parts and aero sections must share the rebuild-start frame.
3. Change attachment topology, relative part pose or animated geometry during a pending export: it must retry through the existing bounded rebuild path, rather than publish mixed data.
4. Check `geometry_snapshot=instantaneous_rebuild_start` and `geometry_capture_ut_s`, then compare independent FARC prediction with a separate flight log. A low recorded-coefficient replay residual is not this acceptance test.

The fixed format remains version 5; the two snapshot fields are optional metadata. Existing files do not become corrected merely by installing the new plugin. This export captures an instantaneous physical shape, not an automatically straightened nominal craft.
