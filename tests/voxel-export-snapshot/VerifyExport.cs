using System;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using System.Web.Script.Serialization;

// Exercise the actual DLL's complete JSON writer without starting KSP.
internal static class VerifyExport
{
    private static Assembly assembly;
    private static readonly double[] X = {1, 0, 0};
    private static readonly double[] Y = {0, 1, 0};
    private static readonly double[] Z = {0, 0, 1};
    private static readonly double[] Zero = {0, 0, 0};

    private static object Create(string name)
    {
        return Activator.CreateInstance(assembly.GetType(name, true), true);
    }

    private static void Set(object obj, string name, object value)
    {
        obj.GetType().GetField(name).SetValue(obj, value);
    }

    private static object Part(uint id, bool fin)
    {
        object part = Create("FerramAerospaceResearch.FARAeroComponents.VoxelPartExportData");
        Set(part, "persistentId", id);
        Set(part, "internalName", fin ? "gridfin" : "KK.F9demo.S1RCS");
        Set(part, "isGridFin", fin);
        Set(part, "positionRoot", Zero);
        Set(part, "comRoot", Zero);
        Set(part, "inertiaReferenceRoot", Zero);
        Set(part, "rightRoot", X);
        Set(part, "upRoot", Y);
        Set(part, "forwardRoot", Z);
        Set(part, "hingeAxisRoot", fin ? X : null);
        return part;
    }

    public static int Main(string[] args)
    {
        assembly = Assembly.LoadFrom(Path.GetFullPath(args[0]));
        object grid = Create("FerramAerospaceResearch.FARPartGeometry.VoxelGridExportData");
        Set(grid, "elementSize", 1.0);
        Set(grid, "originRoot", Zero);
        Set(grid, "dimensions", new[] {1, 1, 1});
        Set(grid, "totalVoxelCount", 1);
        Set(grid, "occupancyRle", new List<int[]> {new[] {0, 1}});
        Type cell = assembly.GetType("FerramAerospaceResearch.FARPartGeometry.VoxelCellExportData", true);
        Set(grid, "activeVoxels", Activator.CreateInstance(typeof(List<>).MakeGenericType(cell)));

        object model = Create("FerramAerospaceResearch.FARAeroComponents.VoxelAeroModelExportData");
        Set(model, "mainAxisRoot", Y);
        Set(model, "canonicalTransverseXRoot", X);
        Set(model, "canonicalTransverseZRoot", Z);

        object data = Create("FerramAerospaceResearch.FARAeroComponents.VoxelFixedExportData");
        Set(data, "craftName", "RCS followed by grid fin regression");
        Set(data, "geometryCaptureUtS", (double?)123.5);
        Set(data, "referenceComRoot", Zero);
        Set(data, "canonicalTransverseXRoot", X);
        Set(data, "canonicalTransverseZRoot", Z);
        Set(data, "grid", grid);
        Set(data, "aeroModel", model);
        object rcs = Part(1, false);
        Array parts = Array.CreateInstance(rcs.GetType(), 2);
        parts.SetValue(rcs, 0);
        parts.SetValue(Part(2, true), 1);
        Set(data, "parts", parts);

        Type writer = assembly.GetType("FerramAerospaceResearch.FARAeroComponents.VoxelFixedJsonWriter", true);
        try
        {
            writer.GetMethod("Write", BindingFlags.Static | BindingFlags.NonPublic)
                .Invoke(null, new[] {(object)args[1], data});
        }
        catch (TargetInvocationException error)
        {
            Console.WriteLine(error.InnerException);
            return args.Length == 3 && args[2] == "expect-null-error"
                && error.InnerException is NullReferenceException ? 0 : 1;
        }
        if (args.Length == 3) throw new Exception("Old DLL did not reproduce the expected failure.");

        var parsed = new JavaScriptSerializer().Deserialize<Dictionary<string, object>>(File.ReadAllText(args[1]));
        if (Convert.ToDouble(parsed["geometry_capture_ut_s"]) != 123.5
            || (string)parsed["geometry_snapshot"] != "instantaneous_rebuild_start")
            throw new Exception("Snapshot metadata missing.");
        var exported = (System.Collections.ArrayList)parsed["parts"];
        var rcsJson = (Dictionary<string, object>)exported[0];
        var finJson = (Dictionary<string, object>)exported[1];
        if (rcsJson["hinge_axis_root"] != null) throw new Exception("RCS hinge axis must be null.");
        var axis = (System.Collections.ArrayList)finJson["hinge_axis_root"];
        if (axis.Count != 3 || Convert.ToDouble(axis[0]) != 1 || Convert.ToDouble(axis[1]) != 0
            || Convert.ToDouble(axis[2]) != 0) throw new Exception("Grid fin hinge axis changed.");
        if (!parsed.ContainsKey("raw_aero_sections")) throw new Exception("Export was truncated.");
        Console.WriteLine("PASS: complete JSON; RCS null hinge; following grid-fin axis [1,0,0]; final section present.");
        return 0;
    }
}
