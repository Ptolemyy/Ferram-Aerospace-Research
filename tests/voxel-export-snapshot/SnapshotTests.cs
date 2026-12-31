using System;
using System.Collections;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.Serialization;
using UnityEngine;

internal static class SnapshotTests
{
    private static Assembly assembly;
    private const string Prefix = "FerramAerospaceResearch.FARAeroComponents.";
    private const BindingFlags Any = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.Static;
    private static int checks;
    private static Type Type(string name) => assembly.GetType(Prefix + name, true);
    private static object New(string name) => Activator.CreateInstance(Type(name), true);
    private static void Set(object obj, string field, object value) => obj.GetType().GetField(field, Any).SetValue(obj, value);
    private static object Get(object obj, string field) => obj.GetType().GetField(field, Any).GetValue(obj);
    private static void Check(bool valid, string message)
    {
        if (!valid) throw new Exception(message);
        ++checks;
    }
    private static void Near(double[] actual, Vector3 expected, string label, double tolerance = 0.0001)
    {
        Check(actual.Length == 3, label + " length");
        for (int i = 0; i < 3; i++) Check(Math.Abs(actual[i] - expected[i]) < tolerance, label + " axis " + i);
    }
    private static Matrix4x4 Pose(double degrees, Vector3 position)
    {
        double a = degrees * Math.PI / 180;
        Matrix4x4 m = Matrix4x4.identity;
        m.m00 = m.m22 = (float)Math.Cos(a);
        m.m02 = (float)Math.Sin(a); m.m20 = -(float)Math.Sin(a);
        m.m03 = position.x; m.m13 = position.y; m.m23 = position.z;
        return m;
    }
    private static Matrix4x4 RigidInverse(Matrix4x4 m)
    {
        Matrix4x4 r = Matrix4x4.identity;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) r[i,j] = m[j,i];
        Vector3 t = -r.MultiplyVector(new Vector3(m.m03, m.m13, m.m23));
        r.m03=t.x; r.m13=t.y; r.m23=t.z;
        return r;
    }
    private static object Frame(Matrix4x4 partToRoot) => Activator.CreateInstance(
        Type("VoxelPartExportFrame"), Any, null, new object[] {42u, "body", partToRoot}, null);
    private static object Export(object frame, Vector3 point, Vector3 axis, Vector3 normal) =>
        frame.GetType().GetMethod("Export", Any).Invoke(frame, new object[] {point, axis, normal, 0.25f});
    private static object Part(Matrix4x4 m)
    {
        object p = New("VoxelPartExportData");
        Set(p,"positionRoot", Array(m.MultiplyPoint3x4(Vector3.zero)));
        Set(p,"rightRoot", Array(m.MultiplyVector(Vector3.right).normalized));
        Set(p,"upRoot", Array(m.MultiplyVector(Vector3.up).normalized));
        Set(p,"forwardRoot", Array(m.MultiplyVector(Vector3.forward).normalized));
        return p;
    }
    private static double[] Array(Vector3 v) => new[] {(double)v.x, v.y, v.z};
    private static bool Matches(object saved, Matrix4x4 now) =>
        (bool)Type("VoxelPartExportFrame").GetMethod("MatchesPose", Any).Invoke(null,new object[]{saved,now});

    private static void MotionAndFlex()
    {
        Matrix4x4 rootAtStart = Pose(17, new Vector3(120,-30,45));
        Matrix4x4 relative = Pose(-9,new Vector3(1,-22,0));
        Matrix4x4 partAtStart = rootAtStart * relative;
        Matrix4x4 commonMotion = Pose(65,new Vector3(-20,10,50));
        Matrix4x4 rootAtWrite = commonMotion * rootAtStart;
        Matrix4x4 partAtWrite = commonMotion * partAtStart;
        Matrix4x4 atStart = RigidInverse(rootAtStart) * partAtStart;
        Matrix4x4 atWrite = RigidInverse(rootAtWrite) * partAtWrite;
        object saved = Part(atStart);
        Check(Matches(saved,atWrite),"Common world motion must not invalidate a snapshot.");
        Matrix4x4 flex = atWrite; flex.m03 += .02f;
        Check(!Matches(saved,flex),"2 cm relative flex must invalidate the snapshot.");
        Check(!Matches(saved,atWrite * Pose(.2f,Vector3.zero)),"Relative rotation must invalidate the snapshot.");
        Matrix4x4 invalid = atWrite; invalid.m03 = float.NaN;
        Check(!Matches(saved,invalid),"NaN must invalidate the snapshot.");
        object frame = Frame(atStart);
        Vector3 localPoint = new Vector3(.2f,-.7f,.4f);
        object first = Export(frame,localPoint,Vector3.up,Vector3.right);
        object second = Export(frame,localPoint,Vector3.up,Vector3.right);
        Near((double[])Get(first,"applicationPointRoot"),relative.MultiplyPoint3x4(localPoint),"captured point");
        Near((double[])Get(second,"xReferenceRoot"),relative.MultiplyVector(Vector3.up),"captured direction");
        Matrix4x4 oldMixedTimeGrid = RigidInverse(rootAtWrite) * rootAtStart;
        Check(oldMixedTimeGrid.MultiplyPoint3x4(Vector3.zero).magnitude > 1,
            "Fixture must reproduce the old mixed-time grid offset.");
        Matrix4x4 frozenGrid = RigidInverse(rootAtStart) * rootAtStart;
        Near(Array(frozenGrid.MultiplyPoint3x4(localPoint)),localPoint,"single-epoch grid");
        Console.WriteLine("PASS rigid translation/rotation invariance; relative flex/rotation rejected; old mixed-time failure reproduced.");
    }

    private static void FrozenSection()
    {
        Type moduleType = Type("FARAeroPartModule");
        // Deliberately has no live Part or Unity Transform. Frozen export must
        // succeed without dereferencing either while preserving the section.
        object module = FormatterServices.GetUninitializedObject(moduleType);
        var baseAssembly = Assembly.LoadFrom(Path.Combine(Path.GetDirectoryName(assembly.Location),"FerramAerospaceResearch.Base.dll"));
        Type comparerType = baseAssembly.GetType("FerramAerospaceResearch.ObjectReferenceEqualityComparer`1",true).MakeGenericType(moduleType);
        object comparer = comparerType.GetProperty("Default",BindingFlags.Public|BindingFlags.Static|BindingFlags.DeclaredOnly).GetValue(null);
        Type dictType = typeof(System.Collections.Generic.Dictionary<,>).MakeGenericType(moduleType,Type("VoxelPartExportFrame"));
        IDictionary frames = (IDictionary)Activator.CreateInstance(dictType, new[] {comparer});
        Matrix4x4 pose = Pose(8,new Vector3(0,-20,0));
        frames.Add(module,Frame(pose));
        Type sectionType = Type("FARAeroSection");
        object section = FormatterServices.GetUninitializedObject(sectionType);
        Type partDataType = sectionType.GetNestedType("PartData",BindingFlags.Public);
        object part = Activator.CreateInstance(partDataType);
        Set(part,"aeroModule",module);
        Set(part,"centroidPartSpace",new Vector3(.1f,2,0));
        Set(part,"xRefVectorPartSpace",Vector3.up);
        Set(part,"nRefVectorPartSpace",Vector3.right);
        Set(part,"dragFactor",.25f);
        IList parts = (IList)Activator.CreateInstance(typeof(System.Collections.Generic.List<>).MakeGenericType(partDataType));
        parts.Add(part);Set(section,"partData",parts);
        Type curveType = assembly.GetType("FerramAerospaceResearch.FARFloatCurve",true);
        foreach(string name in new[]{"xForcePressureAoA0","xForcePressureAoA180","xForceSkinFriction"})
            Set(section,name,Activator.CreateInstance(curveType,2));
        Set(section,"worldNormalVector",Vector3.right);
        var export = sectionType.GetMethods(Any).Single(m=>m.Name=="CaptureExportData" && m.GetParameters().Length==2);
        object result = export.Invoke(section,new object[]{Matrix4x4.identity,frames});
        System.Array exported=(System.Array)Get(result,"parts");
        Check(exported.Length==1,"Frozen section part must not be dropped.");
        object item=exported.GetValue(0);
        Near((double[])Get(item,"applicationPointRoot"),pose.MultiplyPoint3x4(new Vector3(.1f,2,0)),"section point");
        Check((uint)Get(item,"persistentId")==42,"Captured identity preserved.");
        Check(Math.Abs((double)Get(item,"dragFactor")-.25)<1e-8,"Drag factor preserved.");

        // FAR merges in part-local space. The frozen export must commute
        // with that merge rather than introducing a world-origin offset.
        Type indexType=typeof(System.Collections.Generic.Dictionary<,>).MakeGenericType(moduleType,typeof(int));
        IDictionary indices=(IDictionary)Activator.CreateInstance(indexType,new[]{comparer});
        indices.Add(module,0);Set(section,"handledAeroModulesIndexDict",indices);
        object incoming=FormatterServices.GetUninitializedObject(sectionType);
        object part2=Activator.CreateInstance(partDataType);
        Set(part2,"aeroModule",module);
        Set(part2,"centroidPartSpace",new Vector3(.1f,4,0));
        Set(part2,"xRefVectorPartSpace",Vector3.up);
        Set(part2,"nRefVectorPartSpace",Vector3.right);
        Set(part2,"dragFactor",.75f);
        IList parts2=(IList)Activator.CreateInstance(typeof(System.Collections.Generic.List<>).MakeGenericType(partDataType));
        parts2.Add(part2);Set(incoming,"partData",parts2);
        foreach(string name in new[]{"xForcePressureAoA0","xForcePressureAoA180","xForceSkinFriction"})
            Set(incoming,name,Activator.CreateInstance(curveType,2));
        sectionType.GetMethod("MergeAeroSection",Any).Invoke(section,new[]{incoming});
        object merged=export.Invoke(section,new object[]{Matrix4x4.identity,frames});
        object mergedPart=((System.Array)Get(merged,"parts")).GetValue(0);
        Near((double[])Get(mergedPart,"applicationPointRoot"),pose.MultiplyPoint3x4(new Vector3(.1f,3,0)),"merged point");
        Near((double[])Get(mergedPart,"xReferenceRoot"),pose.MultiplyVector(Vector3.up),"merged axis");
        Check(Math.Abs((double)Get(mergedPart,"dragFactor")-.5)<1e-8,"Merged drag factor preserved.");
        frames.Clear();
        try { export.Invoke(section,new object[]{Matrix4x4.identity,frames}); throw new Exception("Missing part accepted."); }
        catch(TargetInvocationException e) {Check(e.InnerException is InvalidOperationException,"Missing part must fail explicitly.");}
        Console.WriteLine("PASS actual compiled section exporter and FAR merge use captured pose/identity without a live Part; missing part rejected.");
    }

    public static int Main(string[] args)
    {
    try
    {
        assembly=Assembly.LoadFrom(Path.GetFullPath(args[0]));
        MotionAndFlex();FrozenSection();
        Console.WriteLine("PASS " + checks + " assertions.");return 0;
    }
    catch(Exception e){Console.Error.WriteLine(e);return 1;}
    }
}
