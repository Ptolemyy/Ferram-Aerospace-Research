using System;
using System.Collections.Generic;
using System.Globalization;
using System.Reflection;
using System.Text;
using UnityEngine;
using ferram4;

namespace FerramAerospaceResearch.FARAeroComponents
{
    // Read-only, explicitly selected SEP surfaces. No grid-fin name filter,
    // editor export hooks, deployment changes or generic hinge guesses.
    public static class FlightWingFixedExport
    {
        const BindingFlags Fields = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic;
        static object Field(object value, string name) {
            if (value == null) throw new InvalidOperationException("Missing wing adapter");
            for (Type type=value.GetType();type!=null;type=type.BaseType) {
                var f=type.GetField(name,Fields); if(f!=null)return f.GetValue(value);
            }
            throw new InvalidOperationException("Missing wing field: "+name);
        }
        static string N(double x) {
            if(double.IsNaN(x)||double.IsInfinity(x))throw new InvalidOperationException("Nonfinite WingFixed value");
            return x.ToString("R",CultureInfo.InvariantCulture);
        }
        static string Q(string x) { var b=new StringBuilder("\""); foreach(char c in x??"") { switch(c) { case '"':b.Append("\\\"");break; case '\\':b.Append("\\\\");break; case '\n':b.Append("\\n");break; case '\r':b.Append("\\r");break; case '\t':b.Append("\\t");break; default:if(c<32)b.Append("\\u"+((int)c).ToString("x4"));else b.Append(c);break;} } return b.Append('"').ToString(); }
        static string V(Vector3 x) { return "["+N(x.x)+","+N(x.y)+","+N(x.z)+"]"; }
        static string A(double[] x) { var a=new string[x.Length];for(int i=0;i<x.Length;i++)a[i]=N(x[i]);return "["+string.Join(",",a)+"]"; }
        static string Tag(Part p) {
            foreach(PartModule m in p.Modules)if(m.GetType().Name=="KOSNameTag")return ((string)Field(m,"nameTag")??"").Trim();
            return "";
        }
        static Vector3 Vector(Tuple<double,double,double> a) {return new Vector3((float)a.Item1,(float)a.Item2,(float)a.Item3);}
        static void Outer(double[] dst, Vector3 a,double w) {for(int i=0;i<3;i++)for(int j=0;j<3;j++)dst[3*i+j]+=w*a[i]*a[j];}
        // Standalone FAR entry: capture only current wing and mass properties.
        // Never requests voxelization, reads a voxel file, or changes vessel state.
        public static string Capture(Vessel vessel)
        {
            if (!HighLogic.LoadedSceneIsFlight || vessel == null || !vessel.loaded || vessel.packed || vessel.rootPart == null)
                throw new InvalidOperationException("WingFixed requires a loaded, unpacked flight vessel");
            var frame=FerramAerospaceResearch.FARGUI.FAREditorGUI.StaticAnalysisGraphGUI.BuildCanonicalExportFrame(vessel.rootPart,vessel.parts);
            return Capture(vessel,new List<string>{"gridfin_0","gridfin_2","gridfin_3","gridfin_1"},
                Tuple.Create((double)frame.xRoot.x,(double)frame.xRoot.y,(double)frame.xRoot.z),
                Tuple.Create((double)frame.zRoot.x,(double)frame.zRoot.y,(double)frame.zRoot.z),vessel.rootPart.persistentId);
        }

        public static string Capture(Vessel vessel,List<string> selectedTags,Tuple<double,double,double> canonicalX,
                                        Tuple<double,double,double> canonicalZ,uint expectedRoot)
        {
            if(vessel.rootPart.persistentId!=expectedRoot)throw new InvalidOperationException("Voxel/WingFixed root mismatch");
            if(selectedTags==null||selectedTags.Count!=4||new HashSet<string>(selectedTags).Count!=4)throw new ArgumentException("Exactly four ordered unique wing tags required");
            Vector3 x=Vector(canonicalX),z=Vector(canonicalZ),y=Vector3.up;
            if(Math.Abs(x.magnitude-1)>1e-5||Math.Abs(z.magnitude-1)>1e-5||Math.Abs(Vector3.Dot(x,y))>1e-5||
                Math.Abs(Vector3.Dot(z,y))>1e-5||Math.Abs(Vector3.Dot(x,z))>1e-5||Vector3.Dot(Vector3.Cross(x,y),z)<.99999)
                throw new ArgumentException("Invalid paired canonical axes");
            Transform root=vessel.rootPart.partTransform;
            Func<Vector3,Vector3> canonical = r=>new Vector3(Vector3.Dot(x,r),Vector3.Dot(y,r),Vector3.Dot(z,r));
            Func<Vector3,Vector3> direction = w=>canonical(root.InverseTransformDirection(w));
            Func<Vector3,Vector3> point = w=>canonical(root.InverseTransformPoint(w));
            Vector3 com=point((Vector3)vessel.CoMD);
            var sb=new StringBuilder(24000);
            sb.Append("{\"format\":\"aeroglide_wing_fixed\",\"format_version\":1,\"coordinate_frame\":\"FAR canonical root frame; SI; Unity handedness\",");
            sb.Append("\"craft_name\":").Append(Q(vessel.vesselName)).Append(",\"root_part_persistent_id\":").Append(expectedRoot);
            sb.Append(",\"capture_ut_s\":").Append(N(Planetarium.GetUniversalTime())).Append(",\"physical_mass_kg\":").Append(N(vessel.totalMass*1000));
            sb.Append(",\"reference_com_root_m\":").Append(V(com)).Append(",\"canonical_transverse_x_root\":").Append(V(x)).Append(",\"canonical_transverse_z_root\":").Append(V(z));
            sb.Append(",\"wings\":[");var tags=new HashSet<string>();
            for(int index=0;index<selectedTags.Count;index++){
                var matches=vessel.parts.FindAll(part=>Tag(part)==selectedTags[index]);
                if(matches.Count!=1)throw new InvalidOperationException("Selected wing tag is missing or ambiguous");Part p=matches[0];
                var far=p.Modules.GetModule<FARControllableSurface>();PartModule adapter=null;
                foreach(PartModule m in p.Modules)if(m.moduleName=="ModuleSEPFARAdapter")adapter=m;
                if(far==null||adapter==null||p.Rigidbody==null)throw new InvalidOperationException("WingFixed v1 requires a bound physical SEP FAR surface");
                if(!p.Modules.Contains("GeometryPartModule"))throw new InvalidOperationException("Wing lacks FAR geometry module");
                var frame=(Transform)Field(adapter,"Frame");var mesh=(Transform)Field(adapter,"Mesh");
                if(frame==null||mesh==null||mesh.parent==null)throw new InvalidOperationException("SEP wing frame not initialized");
                string tag=Tag(p);if(tag.Length==0||!tags.Add(tag))throw new InvalidOperationException("Wing tags must be unique and nonempty");
                Vector3 px=mesh.parent.TransformVector(Vector3.right),py=mesh.parent.TransformVector(Vector3.up),pz=mesh.parent.TransformVector(Vector3.forward);
                float parity=Mathf.Sign(Vector3.Dot(Vector3.Cross(px,py),pz));if(parity==0)throw new InvalidOperationException("Degenerate mesh parent");
                // SEP AnimationPrefix: localRotation = AngleAxis(-FARangle, X)*neutral.
                Vector3 hinge=direction(parity*px.normalized);
                if(index>0)sb.Append(',');sb.Append('{');
                sb.Append("\"index\":").Append(index).Append(",\"persistent_id\":").Append(p.persistentId).Append(",\"part_tag\":").Append(Q(tag));
                sb.Append(",\"part_name\":").Append(Q(p.partInfo.title)).Append(",\"surface_kind\":\"sep_far_wing\"");
                sb.Append(",\"span_m\":").Append(N(far.b_2_actual)).Append(",\"chord_m\":").Append(N(far.MAC_actual)).Append(",\"area_m2\":").Append(N(far.S));
                sb.Append(",\"taper_ratio\":").Append(N(far.TaperRatio)).Append(",\"sweep_deg\":").Append(N(far.MidChordSweep));
                sb.Append(",\"control_fraction\":").Append(N(far.ctrlSurfFrac)).Append(",\"max_deflect_deg\":").Append(N(Math.Abs(far.maxdeflect)));
                sb.Append(",\"reference_deflection_deg\":").Append(N(far.CurrentDeflection));
                sb.Append(",\"aero_right_root\":").Append(V(direction(frame.right))).Append(",\"aero_up_root\":").Append(V(direction(frame.up))).Append(",\"aero_normal_root\":").Append(V(direction(frame.forward)));
                sb.Append(",\"aero_centroid_root_m\":").Append(V(point(far.WingCentroid()))).Append(",\"mount_root_m\":").Append(V(point(p.partTransform.position)));
                sb.Append(",\"hinge_axis_root\":").Append(V(hinge)).Append(",\"hinge_pivot_root_m\":").Append(V(point(mesh.position))).Append(",\"mesh_rotation_sign\":-1");
                sb.Append(",\"aero_normal_convention\":\"up*sin(FARangle*control_fraction)+normal*cos(FARangle*control_fraction)\"");
                sb.Append(",\"part_mass_kg\":").Append(N(p.Rigidbody.mass*1000)).Append(",\"non_side_attach\":").Append(N(far.nonSideAttach));
                sb.Append(",\"far_exposure\":{\"exposed_area_m2\":").Append(N(far.GetExposedAreaFactor())).Append(",\"total_exposed_area_m2\":").Append(N(far.GetTotalExposedAreaFactor())).Append(",\"initial_shielded\":").Append(far.isShielded?"true":"false").Append("}}");
            }
            sb.Append("],\"rigidbodies\":[");var bodies=new HashSet<Rigidbody>();var total=new double[9];bool first=true;
            foreach(Part p in vessel.parts){
                Rigidbody b=p.Rigidbody;if(b==null||!bodies.Add(b))continue;
                Quaternion rotation=b.rotation*b.inertiaTensorRotation;var tensor=new double[9];
                Outer(tensor,direction(rotation*Vector3.right),b.inertiaTensor.x*1000);
                Outer(tensor,direction(rotation*Vector3.up),b.inertiaTensor.y*1000);
                Outer(tensor,direction(rotation*Vector3.forward),b.inertiaTensor.z*1000);
                Vector3 center=point(b.worldCenterOfMass),d=center-com;double mass=b.mass*1000;
                for(int i=0;i<3;i++)for(int j=0;j<3;j++)total[3*i+j]+=tensor[3*i+j]+mass*((i==j?d.sqrMagnitude:0)-d[i]*d[j]);
                if(!first)sb.Append(',');first=false;
                sb.Append("{\"persistent_id\":").Append(p.persistentId).Append(",\"mass_kg\":").Append(N(mass)).Append(",\"com_root_m\":").Append(V(center));
                sb.Append(",\"intrinsic_inertia_about_com_kg_m2\":").Append(A(tensor)).Append('}');
            }
            sb.Append("],\"inertia_about_vessel_com_kg_m2\":").Append(A(total)).Append('}');return sb.ToString();
        }
    }
}
