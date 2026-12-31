using System;
using System.IO;
using System.Linq;
using Mono.Cecil;
using Mono.Cecil.Cil;
class WingFixedNativeTests
{
    static void Require(bool ok,string message){if(!ok)throw new Exception(message);}
    static MethodDefinition Method(AssemblyDefinition a,string type,string name){return a.MainModule.Types.Single(t=>t.FullName==type).Methods.Single(m=>m.Name==name);}
    static string[] Code(MethodDefinition m){return m.Body.Instructions.Select(i=>i.OpCode.Name+" "+(i.Operand==null?"":i.Operand.ToString())).ToArray();}
    static void Main(string[] args){
        var a=AssemblyDefinition.ReadAssembly(args[0]);
        var old=AssemblyDefinition.ReadAssembly(args[1]);
        var service=AssemblyDefinition.ReadAssembly(args[2]);{
            const string aero="FerramAerospaceResearch.FARAeroComponents.FARVesselAero";
            var menu=Method(a,"FerramAerospaceResearch.FARGUI.FARFlightGUI.FlightGUI","MainFlightGUIWindow");
            Require(menu.Body.Instructions.Count(i=>i.OpCode==OpCodes.Ldstr&&Equals(i.Operand,"Flight WingFixed -> JSON"))==1,"Native FAR menu must contain one WingFixed button");
            Require(menu.Body.Instructions.Count(i=>i.Operand is MethodReference&&((MethodReference)i.Operand).Name=="ExportFlightWingFixedJson")==1,"Native button must call native export");
            var writer=Method(a,aero,"ExportFlightWingFixedJson");
            Require(writer.Body.Instructions.Any(i=>i.OpCode==OpCodes.Ldstr&&Equals(i.Operand,"wing_fixed")),"WingFixed output kind missing");
            Require(!Code(writer).Any(x=>x.Contains("Voxel")||x.Contains("JsonUtility")||x.Contains("Krpc")),"WingFixed export unexpectedly depends on voxel/service/paired parser");
            var capture=a.MainModule.Types.Single(t=>t.Name=="FlightWingFixedExport");
            foreach(var m in capture.Methods.Where(m=>m.HasBody))Require(!Code(m).Any(x=>x.Contains("KrpcVesselState")||x.Contains("RequestFlightVoxel")||x.Contains("WriteVoxelFixed")||x.Contains("JsonUtility")),"Capture retains unwanted dependencies");
            Require(a.MainModule.AssemblyReferences.All(x=>x.Name!="KrpcVesselState"),"FAR must not depend on VesselState");
            Require(service.MainModule.Types.All(t=>t.Name!="WingFixedFlightGui"),"Obsolete menu injection still present");
            foreach(string name in new[]{"ExportFlightFinFixedJson","RequestFlightVoxelFixedExport","CompleteFlightVoxelFixedExport"}){
                Require(Code(Method(a,aero,name)).SequenceEqual(Code(Method(old,aero,name))),"Existing FAR export changed: "+name);
            }
            Console.WriteLine("PASS: native WingFixed button/writer; no voxel request/read or service dependency; obsolete injection removed; original exporters preserved.");
        }
    }
}
