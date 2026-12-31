/*
Ferram Aerospace Research v0.16.1.2 "Marangoni"
=========================
Aerodynamics model for Kerbal Space Program

Copyright 2022, Michael Ferrara, aka Ferram4

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   Ferram Aerospace Research is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with Ferram Aerospace Research.  If not, see <http://www.gnu.org/licenses/>.

   Serious thanks:		a.g., for tons of bugfixes and code-refactorings
				stupid_chris, for the RealChuteLite implementation
            			Taverius, for correcting a ton of incorrect values
				Tetryds, for finding lots of bugs and issues and not letting me get away with them, and work on example crafts
            			sarbian, for refactoring code for working with MechJeb, and the Module Manager updates
            			ialdabaoth (who is awesome), who originally created Module Manager
                        	Regex, for adding RPM support
				DaMichel, for some ferramGraph updates and some control surface-related features
            			Duxwing, for copy editing the readme

   CompatibilityChecker by Majiir, BSD 2-clause http://opensource.org/licenses/BSD-2-Clause

   Part.cfg changes powered by sarbian & ialdabaoth's ModuleManager plugin; used with permission
	http://forum.kerbalspaceprogram.com/threads/55219

   ModularFLightIntegrator by Sarbian, Starwaster and Ferram4, MIT: http://opensource.org/licenses/MIT
	http://forum.kerbalspaceprogram.com/threads/118088

   Toolbar integration powered by blizzy78's Toolbar plugin; used with permission
	http://forum.kerbalspaceprogram.com/threads/60863
 */

using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Reflection;
using System.Text.RegularExpressions;
using ferram4;
using FerramAerospaceResearch.FARGUI.FAREditorGUI.Simulation;
using FerramAerospaceResearch.FARPartGeometry;
using KSP.Localization;
using UnityEngine;

namespace FerramAerospaceResearch.FARGUI.FAREditorGUI
{
    internal class StaticAnalysisGraphGUI : IDisposable
    {
        private ferramGraph _graph = new ferramGraph(400, 350);

        private double lastMaxBounds, lastMinBounds;
        private bool isMachMode;

        private GraphInputs aoASweepInputs, machSweepInputs;
        private GUIDropDown<int> flapSettingDropdown;
        private GUIDropDown<CelestialBody> bodySettingDropdown;
        private EditorSimManager simManager;

        private Vector3 upperAoAVec, lowerAoAVec;
        private float pingPongAoAFactor;

        private string _exportName = "sweep2d";  // user-editable 2D-sweep CSV base name
        private string _finGeometrySignature = "";
        private string _finVoxelSignature = "";
        private long _requiredFinVoxelGeneration = -1;
        private int _finVoxelRetryCount;
        private bool _finVoxelFailureLogged;

        private sealed class ExportPartState
        {
            public int index;
            public uint persistentId;
            public string name;
            public bool physical;
            public double massTonnes;
            public Vector3d centerOfMassRoot;
        }

        private sealed class ExportResourceState
        {
            public int partIndex;
            public uint persistentId;
            public string partName;
            public string resourceName;
            public double amount;
            public double maxAmount;
        }

        private sealed class ExportGridFinState
        {
            public int partIndex;
            public uint persistentId;
            public string partName;
            public double deployScalar;
            public int deployTarget;
            public bool deployed;
            public bool animationMoving;
            public bool stockDeploy;
            public double currentAngleDeg;
            public double authorityDeg;

            public bool Neutral => !stockDeploy && Math.Abs(currentAngleDeg) <= 0.25;
            public bool Ready => deployed && !animationMoving && Neutral;
        }

        private sealed class ExportState
        {
            public string craftName;
            public double massTonnes;
            public Vector3d centerOfMassRoot;
            public long voxelGeneration;
            public long voxelRequestGeneration;
            public long requiredVoxelGeneration;
            public readonly List<ExportPartState> parts = new List<ExportPartState>();
            public readonly List<ExportResourceState> resources = new List<ExportResourceState>();
            public readonly List<ExportGridFinState> gridFins = new List<ExportGridFinState>();
        }

        [Serializable]
        public sealed class FinFixedDocument
        {
            public int format_version = 4;
            public string coordinate_frame =
                "FAR canonical root frame: +Y longitudinal, +X toward gridfin_0, +Z toward gridfin_1; vectors use metres";
            public string craft_name;
            public uint root_part_persistent_id;
            public double physical_mass_kg;
            public double[] reference_com_root_m;
            public string canonical_coordinate_frame;
            public double[] canonical_transverse_x_root;
            public double[] canonical_transverse_z_root;
            public bool canonical_frame_from_grid_fin_tags;
            public FinFixedEntry[] fins;
        }

        [Serializable]
        public sealed class FinFixedEntry
        {
            public int index;
            public uint persistent_id;
            public string part_tag;
            public string part_name;
            public double b2_m;
            public double mac_m;
            public double area_m2;
            public double taper_ratio;
            public double mid_chord_sweep_deg;
            public int non_side_attach;
            public int surface_attach_sign;
            public double ctrl_surf_frac;
            public double max_deflect_deg;
            public double part_mass_kg;
            public double[] root_mid_chord_offset_part_m;
            public double[] local_centroid_part_m;
            public double[] mount_position_root_m;
            public double[] part_com_root_m;
            public double[] centroid_root_m;
            public double[] right_root;
            public double[] up_root;
            public double[] forward_root;
            public double reference_deflection_deg;
            public double[] hinge_axis_root;
            public bool direct_control;
            public double deploy_angle_deg;
            public double current_deflection_deg;
            public string far_control_module;
            public double[] control_surface_pivot_part;
            public string control_transform_name;
            public double pitch_axis_percent;
            public double yaw_axis_percent;
            public double roll_axis_percent;
            public double pitch_axis_due_to_aoa_percent;
            public double brake_rudder_percent;
            public bool is_flap;
            public bool is_spoiler;
            public int flap_deflection_level;
            public double max_flap_deflect_deg;
            public bool dynamic_deflection;
            public double dynamic_control_start_speed_mps;
            public double dynamic_control_exponent;
            public double dynamic_min_control;
        }

        public StaticAnalysisGraphGUI(
            EditorSimManager simManager,
            GUIDropDown<int> flapSettingDropDown,
            GUIDropDown<CelestialBody> bodySettingDropdown
        )
        {
            this.simManager = simManager;
            flapSettingDropdown = flapSettingDropDown;
            this.bodySettingDropdown = bodySettingDropdown;

            //Set up defaults for AoA Sweep
            aoASweepInputs = new GraphInputs
            {
                lowerBound = "0",
                upperBound = "25",
                numPts = "100",
                flapSetting = 0,
                pitchSetting = "0",
                otherInput = "0.2"
            };

            //Set up defaults for Mach Sweep
            machSweepInputs = new GraphInputs
            {
                lowerBound = "0",
                upperBound = "3",
                numPts = "100",
                flapSetting = 0,
                pitchSetting = "0",
                otherInput = "2"
            };

            _graph.SetBoundaries(0, 25, 0, 2);
            _graph.SetGridScaleUsingValues(5, 0.5);
            _graph.horizontalLabel = Localizer.Format("FAREditorStaticGraphAoA");
            _graph.verticalLabel = Localizer.Format("FAREditorStaticGraphCoeff");
            _graph.Update();
        }

        public void Dispose()
        {
            aoASweepInputs = machSweepInputs = null;
            flapSettingDropdown = null;
            bodySettingDropdown = null;
            simManager = null;
            _graph = null;
        }

        public void ArrowAnim(ArrowPointer velArrow)
        {
            velArrow.Direction = pingPongAoAFactor < 1
                                     ? Vector3.Slerp(lowerAoAVec, upperAoAVec, pingPongAoAFactor)
                                     : Vector3.Slerp(lowerAoAVec, upperAoAVec, 2 - pingPongAoAFactor);

            pingPongAoAFactor += TimeWarp.deltaTime * 0.5f;

            if (pingPongAoAFactor >= 2)
                pingPongAoAFactor = 0;
        }

        private void SetAngleVectors(double lowerAoA, double upperAoA)
        {
            lowerAoA *= FARMathUtil.deg2rad;
            upperAoA *= FARMathUtil.deg2rad;


            if (EditorDriver.editorFacility == EditorFacility.SPH)
            {
                lowerAoAVec = new Vector3d(0, -Math.Sin(lowerAoA), Math.Cos(lowerAoA));
                upperAoAVec = new Vector3d(0, -Math.Sin(upperAoA), Math.Cos(upperAoA));
            }
            else
            {
                lowerAoAVec = new Vector3d(0, Math.Cos(lowerAoA), Math.Sin(lowerAoA));
                upperAoAVec = new Vector3d(0, Math.Cos(upperAoA), Math.Sin(upperAoA));
            }
        }

        public void Display()
        {
            GUILayout.BeginVertical();

            GUILayout.BeginHorizontal();
            GUILayout.Label(isMachMode
                                ? Localizer.Format("FAREditorStaticMachSweep")
                                : Localizer.Format("FAREditorStaticAoASweep"),
                            GUILayout.Width(250));
            if (GUILayout.Button(isMachMode
                                     ? Localizer.Format("FAREditorStaticSwitchAoA")
                                     : Localizer.Format("FAREditorStaticSwitchMach")))
                isMachMode = !isMachMode;
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GraphDisplay();
            RightGraphInputsGUI(isMachMode ? machSweepInputs : aoASweepInputs);

            GUILayout.EndHorizontal();

            BelowGraphInputsGUI(isMachMode ? machSweepInputs : aoASweepInputs);

            // Full 2D sweep: Mach axis = the Mach-sweep range PLUS integer Mach 4..8,
            // AoA axis = the AoA-sweep range (nose-first) PLUS 155..180 (base-first).
            // Writes a 2D table to <KSP>/FAR_sweeps/<name>.csv (no graph).
            GUILayout.BeginHorizontal();
            GUILayout.Label("CSV name:", GUILayout.Width(70.0F), GUILayout.Height(25.0F));
            _exportName = GUILayout.TextField(_exportName, GUILayout.ExpandWidth(true), GUILayout.Height(25.0F));
            GUI.enabled = !EditorGUI.Instance.VoxelizationUpdateQueued && GridFinGeometrySettled();
            if (GUILayout.Button("2D sweep (Mach x AoA) -> CSV",
                                 GUILayout.Width(220.0F), GUILayout.Height(25.0F)))
                Run2DSweepAndExport();
            GUI.enabled = true;
            if (GUILayout.Button("FinFixed -> JSON", GUILayout.Width(130.0F), GUILayout.Height(25.0F)))
                ExportFinFixedJson();
            GUI.enabled = !EditorGUI.Instance.VoxelizationUpdateQueued;
            if (GUILayout.Button("VoxelFixed -> JSON", GUILayout.Width(140.0F), GUILayout.Height(25.0F)))
                ExportVoxelFixedJson();
            GUI.enabled = true;
            GUILayout.EndHorizontal();

            GUILayout.EndVertical();
        }

        private void GraphDisplay()
        {
            var graphBackingStyle = new GUIStyle(GUI.skin.box);
            graphBackingStyle.hover = graphBackingStyle.active = graphBackingStyle.normal;

            GUILayout.BeginHorizontal();
            GUILayout.BeginVertical(GUILayout.Width(540));

            _graph.Display(0, 0);

            GUILayout.EndVertical();
            GUILayout.EndHorizontal();
        }

        private void RightGraphInputsGUI(GraphInputs input)
        {
            GUILayout.BeginVertical();
            GUILayout.Label(Localizer.Format("FAREditorStabDerivPlanet"));
            bodySettingDropdown.GUIDropDownDisplay();

            GUILayout.Label(Localizer.Format("FAREditorStabDerivFlap"));
            flapSettingDropdown.GUIDropDownDisplay();
            input.flapSetting = flapSettingDropdown.ActiveSelection;
            GUILayout.Label(Localizer.Format("FAREditorStaticPitchSetting"));
            input.pitchSetting = GUILayout.TextField(input.pitchSetting, GUILayout.ExpandWidth(true));
            input.pitchSetting = Regex.Replace(input.pitchSetting, @"[^-?[0-9]*(\.[0-9]*)?]", "");
            GUILayout.Label(Localizer.Format("FAREditorStabDerivSpoiler"));
            input.spoilers = GUILayout.Toggle(input.spoilers,
                                              input.spoilers
                                                  ? Localizer.Format("FAREditorStabDerivSDeploy")
                                                  : Localizer.Format("FAREditorStabDerivSRetract"));

            GUILayout.EndVertical();
        }

        private void BelowGraphInputsGUI(GraphInputs input)
        {
            GUILayout.BeginHorizontal();

            GUILayout.Label(Localizer.Format("FAREditorStaticGraphLowLim"),
                            GUILayout.Width(50.0F),
                            GUILayout.Height(25.0F));
            input.lowerBound = GUILayout.TextField(input.lowerBound, GUILayout.ExpandWidth(true));
            GUILayout.Label(Localizer.Format("FAREditorStaticGraphUpLim"),
                            GUILayout.Width(50.0F),
                            GUILayout.Height(25.0F));
            input.upperBound = GUILayout.TextField(input.upperBound, GUILayout.ExpandWidth(true));
            GUILayout.Label(Localizer.Format("FAREditorStaticGraphPtCount"),
                            GUILayout.Width(70.0F),
                            GUILayout.Height(25.0F));
            input.numPts = GUILayout.TextField(input.numPts, GUILayout.ExpandWidth(true));
            GUILayout.Label(isMachMode ? Localizer.Format("FARAbbrevAoA") : Localizer.Format("FARAbbrevMach"),
                            GUILayout.Width(50.0F),
                            GUILayout.Height(25.0F));
            input.otherInput = GUILayout.TextField(input.otherInput, GUILayout.ExpandWidth(true));

            GUI.enabled = !EditorGUI.Instance.VoxelizationUpdateQueued;
            if (GUILayout.Button(isMachMode
                                     ? Localizer.Format("FAREditorStaticSweepMach")
                                     : Localizer.Format("FAREditorStaticSweepAoA"),
                                 GUILayout.Width(100.0F),
                                 GUILayout.Height(25.0F)))
            {
                input.lowerBound = Regex.Replace(input.lowerBound, @"[^-?[0-9]*(\.[0-9]*)?]", "");
                input.upperBound = Regex.Replace(input.upperBound, @"[^-?[0-9]*(\.[0-9]*)?]", "");
                input.numPts = Regex.Replace(input.numPts, @"[^-?[0-9]*(\.[0-9]*)?]", "");
                input.pitchSetting = Regex.Replace(input.pitchSetting, @"[^-?[0-9]*(\.[0-9]*)?]", "");
                input.otherInput = Regex.Replace(input.otherInput, @"[^-?[0-9]*(\.[0-9]*)?]", "");

                double lowerBound = double.Parse(input.lowerBound);
                lowerBound = lowerBound.Clamp(-90, 90);
                input.lowerBound = lowerBound.ToString(CultureInfo.InvariantCulture);

                double upperBound = double.Parse(input.upperBound);
                upperBound = upperBound.Clamp(lowerBound, 90);
                input.upperBound = upperBound.ToString(CultureInfo.InvariantCulture);

                double numPts = double.Parse(input.numPts);
                numPts = Math.Ceiling(numPts);
                input.numPts = numPts.ToString(CultureInfo.InvariantCulture);

                double pitchSetting = double.Parse(input.pitchSetting);
                pitchSetting = pitchSetting.Clamp(-1, 1);
                input.pitchSetting = pitchSetting.ToString(CultureInfo.InvariantCulture);

                double otherInput = double.Parse(input.otherInput);

                SweepSim sim = simManager.SweepSim;
                if (sim.IsReady())
                {
                    GraphData data;
                    if (isMachMode)
                    {
                        data = sim.MachNumberSweep(otherInput,
                                                   pitchSetting,
                                                   lowerBound,
                                                   upperBound,
                                                   (int)numPts,
                                                   input.flapSetting,
                                                   input.spoilers,
                                                   bodySettingDropdown.ActiveSelection);
                        SetAngleVectors(pitchSetting, pitchSetting);
                    }
                    else
                    {
                        data = sim.AngleOfAttackSweep(otherInput,
                                                      pitchSetting,
                                                      lowerBound,
                                                      upperBound,
                                                      (int)numPts,
                                                      input.flapSetting,
                                                      input.spoilers,
                                                      bodySettingDropdown.ActiveSelection);
                        SetAngleVectors(lowerBound, upperBound);
                    }

                    ExportSweepCsv(data,
                                   isMachMode,
                                   otherInput,
                                   pitchSetting,
                                   input,
                                   bodySettingDropdown.ActiveSelection,
                                   lowerBound,
                                   upperBound);

                    UpdateGraph(data,
                                isMachMode
                                    ? Localizer.Format("FAREditorStaticGraphMach")
                                    : Localizer.Format("FAREditorStaticGraphAoA"),
                                Localizer.Format("FAREditorStaticGraphCoeff"),
                                lowerBound,
                                upperBound);
                }
            }

            GUI.enabled = true;
            GUILayout.EndHorizontal();
        }

        private void UpdateGraph(
            GraphData data,
            string horizontalLabel,
            string verticalLabel,
            double lowerBound,
            double upperBound
        )
        {
            double newMinBounds = double.PositiveInfinity;
            double newMaxBounds = double.NegativeInfinity;

            foreach (double[] yValues in data.yValues)
            {
                newMinBounds = Math.Min(newMinBounds, yValues.Min());
                newMaxBounds = Math.Max(newMaxBounds, yValues.Max());
            }

            // To allow switching between two graph setups to observe differences,
            // use both the current and the previous shown graph to estimate scale
            double minBounds = Math.Min(lastMinBounds, newMinBounds);
            double maxBounds = Math.Max(lastMaxBounds, newMaxBounds);
            lastMaxBounds = newMaxBounds;
            lastMinBounds = newMinBounds;

            double realMin = Math.Min(Math.Floor(minBounds), -0.25);
            double realMax = Math.Max(Math.Ceiling(maxBounds), 0.25);

            _graph.Clear();
            _graph.SetBoundaries(lowerBound, upperBound, realMin, realMax);
            _graph.SetGridScaleUsingValues(5, 0.5);

            for (int i = 0; i < data.yValues.Count; i++)
                _graph.AddLine(data.lineNames[i],
                               data.xValues,
                               data.yValues[i],
                               data.lineColors[i],
                               1,
                               data.lineNameVisible[i]);
            for (int i = 0; i < data.yValues.Count; i++)
                AddZeroMarks(data.lineNames[i], data.xValues, data.yValues[i], realMax - realMin, data.lineColors[i]);

            _graph.horizontalLabel = horizontalLabel;
            _graph.verticalLabel = verticalLabel;
            _graph.Update();
        }

        // Auto-export the just-computed sweep to a CSV under <KSP>/FAR_sweeps/. FAR has
        // no built-in export; the sweep data otherwise lives only in the on-screen graph.
        // For a Mach sweep otherInput is the fixed AoA (deg); for an AoA sweep it is the
        // fixed Mach. (The static sweep runs at SweepSim's fixed altitude -- it has no
        // altitude axis -- so this captures Cd/Cl vs the swept variable at that condition.)
        private void ExportSweepCsv(
            GraphData data,
            bool machMode,
            double otherInput,
            double pitchSetting,
            GraphInputs input,
            CelestialBody body,
            double lowerBound,
            double upperBound
        )
        {
            try
            {
                if (data == null || data.xValues == null || data.yValues.Count == 0)
                    return;

                CultureInfo ci = CultureInfo.InvariantCulture;
                var sb = new System.Text.StringBuilder();

                sb.Append("# FAR ").Append(machMode ? "Mach" : "AoA").Append(" sweep");
                sb.Append(",body=").Append(body != null ? body.bodyName : "?");
                sb.Append(machMode ? ",aoa_deg=" : ",mach=").Append(otherInput.ToString(ci));
                sb.Append(",pitchCtrl=").Append(pitchSetting.ToString(ci));
                sb.Append(",flap=").Append(input.flapSetting.ToString(ci));
                sb.Append(",spoilers=").Append(input.spoilers);
                sb.Append(",range=[").Append(lowerBound.ToString(ci)).Append(',')
                  .Append(upperBound.ToString(ci)).Append(']').Append('\n');

                sb.Append(machMode ? "mach" : "aoa_deg");
                int lines = data.yValues.Count;
                for (int i = 0; i < lines; i++)
                    sb.Append(',').Append((data.lineNames[i] ?? ("col" + i)).Replace(",", " "));
                sb.Append('\n');

                int n = data.xValues.Length;
                for (int r = 0; r < n; r++)
                {
                    sb.Append(data.xValues[r].ToString(ci));
                    for (int i = 0; i < lines; i++)
                    {
                        double[] y = data.yValues[i];
                        sb.Append(',').Append((r < y.Length ? y[r] : 0.0).ToString(ci));
                    }
                    sb.Append('\n');
                }

                string dir = System.IO.Path.Combine(KSPUtil.ApplicationRootPath, "FAR_sweeps");
                System.IO.Directory.CreateDirectory(dir);
                string fname = (machMode ? "machsweep" : "aoasweep") + "_" +
                               DateTime.Now.ToString("yyyyMMdd_HHmmss", ci) + ".csv";
                string path = System.IO.Path.Combine(dir, fname);
                System.IO.File.WriteAllText(path, sb.ToString());

                Debug.Log("[FAR] sweep exported -> " + path);
                ScreenMessages.PostScreenMessage("FAR sweep exported: " + fname,
                                                 5f,
                                                 ScreenMessageStyle.UPPER_CENTER);
            }
            catch (Exception e)
            {
                Debug.LogError("[FAR] sweep export failed: " + e);
            }
        }

        private static string PartDisplayName(Part part)
        {
            if (part?.partInfo != null && !string.IsNullOrEmpty(part.partInfo.title))
                return part.partInfo.title;
            return part?.name ?? "?";
        }

        private static string PartNameTag(Part part)
        {
            if (part == null)
                return string.Empty;
            foreach (PartModule module in part.Modules)
            {
                if (module == null ||
                    !string.Equals(module.GetType().Name, "KOSNameTag",
                                   StringComparison.Ordinal))
                    continue;
                var field = module.GetType().GetField(
                    "nameTag",
                    System.Reflection.BindingFlags.Instance |
                    System.Reflection.BindingFlags.Public |
                    System.Reflection.BindingFlags.NonPublic);
                return (field?.GetValue(module) as string ?? string.Empty).Trim();
            }
            return string.Empty;
        }

        internal struct CanonicalExportFrame
        {
            internal Matrix4x4 rootToCanonical;
            internal Vector3 xRoot;
            internal Vector3 zRoot;
            internal bool fromGridFinTags;
        }

        internal static CanonicalExportFrame BuildCanonicalExportFrame(
            Part root, IEnumerable<Part> parts)
        {
            Vector3 yRoot = Vector3.up;
            Vector3 xRoot = Vector3.zero;
            Vector3 zCandidate = Vector3.zero;
            bool haveX = false;
            bool haveZ = false;
            foreach (Part part in parts)
            {
                if (part == null || part.partTransform == null
                    || !part.Modules.Contains<FARControllableSurface>())
                    continue;
                string tag = PartNameTag(part);
                Vector3 radial = root.partTransform.InverseTransformPoint(
                    part.partTransform.position);
                radial -= yRoot * Vector3.Dot(radial, yRoot);
                if (string.Equals(tag, "gridfin_0",
                                  StringComparison.OrdinalIgnoreCase)
                    && radial.sqrMagnitude > 1.0e-8f)
                {
                    xRoot = radial;
                    haveX = true;
                }
                else if (string.Equals(tag, "gridfin_1",
                                       StringComparison.OrdinalIgnoreCase)
                         && radial.sqrMagnitude > 1.0e-8f)
                {
                    zCandidate = radial;
                    haveZ = true;
                }
            }
            if (!haveX)
                xRoot = Vector3.right;
            xRoot.Normalize();
            Vector3 zRoot = Vector3.Cross(xRoot, yRoot);
            if (haveZ && Vector3.Dot(zRoot, zCandidate) < 0.0f)
                zRoot = -zRoot;
            zRoot.Normalize();
            xRoot = Vector3.Cross(yRoot, zRoot).normalized;
            Matrix4x4 transform = Matrix4x4.identity;
            transform.SetRow(0, new Vector4(xRoot.x, xRoot.y, xRoot.z, 0));
            transform.SetRow(1, new Vector4(yRoot.x, yRoot.y, yRoot.z, 0));
            transform.SetRow(2, new Vector4(zRoot.x, zRoot.y, zRoot.z, 0));
            return new CanonicalExportFrame
            {
                rootToCanonical = transform,
                xRoot = xRoot,
                zRoot = zRoot,
                fromGridFinTags = haveX && haveZ
            };
        }

        private static bool IsNamedGridFin(Part part)
        {
            if (part == null)
                return false;
            string identity = (part.name ?? "") + " " + PartDisplayName(part);
            return identity.IndexOf("grid", StringComparison.OrdinalIgnoreCase) >= 0 &&
                   identity.IndexOf("fin", StringComparison.OrdinalIgnoreCase) >= 0;
        }

        private static double[] VectorArray(Vector3 value)
        {
            return new[] {(double)value.x, value.y, value.z};
        }

        private static double[] VectorArray(Vector3d value)
        {
            return new[] {value.x, value.y, value.z};
        }

        private static void AppendJsonString(System.Text.StringBuilder builder, string value)
        {
            if (value == null)
            {
                builder.Append("null");
                return;
            }

            builder.Append('"');
            foreach (char character in value)
            {
                switch (character)
                {
                    case '"':
                        builder.Append("\\\"");
                        break;
                    case '\\':
                        builder.Append("\\\\");
                        break;
                    case '\b':
                        builder.Append("\\b");
                        break;
                    case '\f':
                        builder.Append("\\f");
                        break;
                    case '\n':
                        builder.Append("\\n");
                        break;
                    case '\r':
                        builder.Append("\\r");
                        break;
                    case '\t':
                        builder.Append("\\t");
                        break;
                    default:
                        if (character < ' ')
                            builder.Append("\\u").Append(((int)character).ToString("x4", CultureInfo.InvariantCulture));
                        else
                            builder.Append(character);
                        break;
                }
            }
            builder.Append('"');
        }

        private static void AppendJsonPropertyStart(System.Text.StringBuilder builder,
                                                    int indentation,
                                                    string name)
        {
            builder.Append(' ', indentation * 2);
            AppendJsonString(builder, name);
            builder.Append(": ");
        }

        private static void AppendJsonPropertyEnd(System.Text.StringBuilder builder, bool hasMore)
        {
            if (hasMore)
                builder.Append(',');
            builder.Append('\n');
        }

        private static void AppendJsonDouble(System.Text.StringBuilder builder,
                                             double value,
                                             string fieldName)
        {
            if (double.IsNaN(value) || double.IsInfinity(value))
                throw new InvalidOperationException("FinFixed JSON cannot encode non-finite value: " + fieldName);
            builder.Append(value.ToString("R", CultureInfo.InvariantCulture));
        }

        private static void AppendJsonProperty(System.Text.StringBuilder builder,
                                               int indentation,
                                               string name,
                                               string value,
                                               bool hasMore)
        {
            AppendJsonPropertyStart(builder, indentation, name);
            AppendJsonString(builder, value);
            AppendJsonPropertyEnd(builder, hasMore);
        }

        private static void AppendJsonProperty(System.Text.StringBuilder builder,
                                               int indentation,
                                               string name,
                                               int value,
                                               bool hasMore)
        {
            AppendJsonPropertyStart(builder, indentation, name);
            builder.Append(value.ToString(CultureInfo.InvariantCulture));
            AppendJsonPropertyEnd(builder, hasMore);
        }

        private static void AppendJsonProperty(System.Text.StringBuilder builder,
                                               int indentation,
                                               string name,
                                               uint value,
                                               bool hasMore)
        {
            AppendJsonPropertyStart(builder, indentation, name);
            builder.Append(value.ToString(CultureInfo.InvariantCulture));
            AppendJsonPropertyEnd(builder, hasMore);
        }

        private static void AppendJsonProperty(System.Text.StringBuilder builder,
                                               int indentation,
                                               string name,
                                               double value,
                                               bool hasMore)
        {
            AppendJsonPropertyStart(builder, indentation, name);
            AppendJsonDouble(builder, value, name);
            AppendJsonPropertyEnd(builder, hasMore);
        }

        private static void AppendJsonProperty(System.Text.StringBuilder builder,
                                               int indentation,
                                               string name,
                                               bool value,
                                               bool hasMore)
        {
            AppendJsonPropertyStart(builder, indentation, name);
            builder.Append(value ? "true" : "false");
            AppendJsonPropertyEnd(builder, hasMore);
        }

        private static void AppendJsonProperty(System.Text.StringBuilder builder,
                                               int indentation,
                                               string name,
                                               double[] values,
                                               bool hasMore)
        {
            AppendJsonPropertyStart(builder, indentation, name);
            if (values == null)
            {
                builder.Append("null");
            }
            else
            {
                builder.Append('[');
                for (int index = 0; index < values.Length; index++)
                {
                    if (index > 0)
                        builder.Append(", ");
                    AppendJsonDouble(builder, values[index], name + "[" + index + "]");
                }
                builder.Append(']');
            }
            AppendJsonPropertyEnd(builder, hasMore);
        }

        private static void AppendFinFixedEntry(System.Text.StringBuilder builder, FinFixedEntry entry)
        {
            if (entry == null)
                throw new InvalidOperationException("FinFixed JSON cannot encode a null fin entry.");

            builder.Append("    {\n");
            AppendJsonProperty(builder, 3, "index", entry.index, true);
            AppendJsonProperty(builder, 3, "persistent_id", entry.persistent_id, true);
            AppendJsonProperty(builder, 3, "part_tag", entry.part_tag, true);
            AppendJsonProperty(builder, 3, "part_name", entry.part_name, true);
            AppendJsonProperty(builder, 3, "b2_m", entry.b2_m, true);
            AppendJsonProperty(builder, 3, "mac_m", entry.mac_m, true);
            AppendJsonProperty(builder, 3, "area_m2", entry.area_m2, true);
            AppendJsonProperty(builder, 3, "taper_ratio", entry.taper_ratio, true);
            AppendJsonProperty(builder, 3, "mid_chord_sweep_deg", entry.mid_chord_sweep_deg, true);
            AppendJsonProperty(builder, 3, "non_side_attach", entry.non_side_attach, true);
            AppendJsonProperty(builder, 3, "surface_attach_sign", entry.surface_attach_sign, true);
            AppendJsonProperty(builder, 3, "ctrl_surf_frac", entry.ctrl_surf_frac, true);
            AppendJsonProperty(builder, 3, "max_deflect_deg", entry.max_deflect_deg, true);
            AppendJsonProperty(builder, 3, "part_mass_kg", entry.part_mass_kg, true);
            AppendJsonProperty(builder, 3, "root_mid_chord_offset_part_m", entry.root_mid_chord_offset_part_m, true);
            AppendJsonProperty(builder, 3, "local_centroid_part_m", entry.local_centroid_part_m, true);
            AppendJsonProperty(builder, 3, "mount_position_root_m", entry.mount_position_root_m, true);
            AppendJsonProperty(builder, 3, "part_com_root_m", entry.part_com_root_m, true);
            AppendJsonProperty(builder, 3, "centroid_root_m", entry.centroid_root_m, true);
            AppendJsonProperty(builder, 3, "right_root", entry.right_root, true);
            AppendJsonProperty(builder, 3, "up_root", entry.up_root, true);
            AppendJsonProperty(builder, 3, "forward_root", entry.forward_root, true);
            AppendJsonProperty(builder, 3, "direct_control", entry.direct_control, true);
            AppendJsonProperty(builder, 3, "deploy_angle_deg", entry.deploy_angle_deg, true);
            AppendJsonProperty(builder, 3, "current_deflection_deg", entry.current_deflection_deg, true);
            AppendJsonProperty(builder, 3, "far_control_module", entry.far_control_module, true);
            AppendJsonProperty(builder, 3, "control_surface_pivot_part", entry.control_surface_pivot_part, true);
            AppendJsonProperty(builder, 3, "control_transform_name", entry.control_transform_name, true);
            AppendJsonProperty(builder, 3, "pitch_axis_percent", entry.pitch_axis_percent, true);
            AppendJsonProperty(builder, 3, "yaw_axis_percent", entry.yaw_axis_percent, true);
            AppendJsonProperty(builder, 3, "roll_axis_percent", entry.roll_axis_percent, true);
            AppendJsonProperty(builder, 3, "pitch_axis_due_to_aoa_percent", entry.pitch_axis_due_to_aoa_percent, true);
            AppendJsonProperty(builder, 3, "brake_rudder_percent", entry.brake_rudder_percent, true);
            AppendJsonProperty(builder, 3, "is_flap", entry.is_flap, true);
            AppendJsonProperty(builder, 3, "is_spoiler", entry.is_spoiler, true);
            AppendJsonProperty(builder, 3, "flap_deflection_level", entry.flap_deflection_level, true);
            AppendJsonProperty(builder, 3, "max_flap_deflect_deg", entry.max_flap_deflect_deg, true);
            AppendJsonProperty(builder, 3, "dynamic_deflection", entry.dynamic_deflection, true);
            AppendJsonProperty(builder, 3, "dynamic_control_start_speed_mps", entry.dynamic_control_start_speed_mps, true);
            AppendJsonProperty(builder, 3, "dynamic_control_exponent", entry.dynamic_control_exponent, true);
            AppendJsonProperty(builder, 3, "dynamic_min_control", entry.dynamic_min_control, false);
            builder.Append("    }");
        }

        private static string SerializeFinFixedDocument(FinFixedDocument document)
        {
            if (document == null)
                throw new ArgumentNullException(nameof(document));
            if (document.fins == null || document.fins.Length == 0)
                throw new InvalidOperationException("FinFixed JSON requires at least one fin entry.");

            var builder = new System.Text.StringBuilder(4096 + document.fins.Length * 2048);
            builder.Append("{\n");
            AppendJsonProperty(builder, 1, "format_version", document.format_version, true);
            AppendJsonProperty(builder, 1, "coordinate_frame", document.coordinate_frame, true);
            AppendJsonProperty(builder, 1, "craft_name", document.craft_name, true);
            AppendJsonProperty(builder, 1, "root_part_persistent_id", document.root_part_persistent_id, true);
            AppendJsonProperty(builder, 1, "physical_mass_kg", document.physical_mass_kg, true);
            AppendJsonProperty(builder, 1, "reference_com_root_m", document.reference_com_root_m, true);
            AppendJsonProperty(builder, 1, "canonical_coordinate_frame", document.canonical_coordinate_frame, true);
            AppendJsonProperty(builder, 1, "canonical_transverse_x_root", document.canonical_transverse_x_root, true);
            AppendJsonProperty(builder, 1, "canonical_transverse_z_root", document.canonical_transverse_z_root, true);
            AppendJsonProperty(builder, 1, "canonical_frame_from_grid_fin_tags", document.canonical_frame_from_grid_fin_tags, true);
            AppendJsonPropertyStart(builder, 1, "fins");
            builder.Append("[\n");
            for (int index = 0; index < document.fins.Length; index++)
            {
                AppendFinFixedEntry(builder, document.fins[index]);
                if (index + 1 < document.fins.Length)
                    builder.Append(',');
                builder.Append('\n');
            }
            builder.Append("  ]\n");
            builder.Append("}\n");
            return builder.ToString();
        }

        internal static void WriteFinFixedJson(string path,
                                               string craftName,
                                               Part root,
                                               IEnumerable<Part> parts,
                                               double physicalMassKg,
            Vector3d referenceComRoot)
        {
            if (string.IsNullOrWhiteSpace(path))
                throw new ArgumentException("FinFixed export path must not be empty.", nameof(path));
            if (root == null || root.partTransform == null)
                throw new InvalidOperationException("The craft root part is not available.");
            if (parts == null)
                throw new InvalidOperationException("The craft part list is not available.");

            var entries = new List<FinFixedEntry>();
            CanonicalExportFrame canonical = BuildCanonicalExportFrame(root, parts);
            var usedTags = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            int untaggedGridFinCount = 0;
            foreach (Part part in parts)
            {
                if (!IsNamedGridFin(part))
                    continue;
                FARControllableSurface far = part.Modules.GetModule<FARControllableSurface>();
                if (far == null)
                    continue;
                string partTag = PartNameTag(part);
                if (string.IsNullOrEmpty(partTag))
                {
                    untaggedGridFinCount++;
                    continue;
                }
                if (!usedTags.Add(partTag))
                    throw new InvalidOperationException(
                        "Grid-fin Part Tags must be unique; duplicate tag: " + partTag);

                Vector3 worldCentroid = far.WingCentroid();
                Vector3 localCentroid = part.partTransform.InverseTransformPoint(worldCentroid);
                Vector3 partComWorld = part.partTransform.TransformPoint(part.CoMOffset);
                double partMassTonnes =
                    part.mass + (part.Resources.Count > 0 ? part.GetResourceMass() : 0);
                entries.Add(new FinFixedEntry
                {
                    index = entries.Count,
                    persistent_id = part.persistentId,
                    part_tag = partTag,
                    part_name = PartDisplayName(part),
                    b2_m = far.b_2_actual,
                    mac_m = far.MAC_actual,
                    area_m2 = far.S,
                    taper_ratio = far.TaperRatio,
                    mid_chord_sweep_deg = far.MidChordSweep,
                    non_side_attach = far.nonSideAttach,
                    surface_attach_sign = far.srfAttachNegative,
                    ctrl_surf_frac = far.ctrlSurfFrac,
                    max_deflect_deg = Math.Abs(far.maxdeflect),
                    part_mass_kg = partMassTonnes * 1000,
                    root_mid_chord_offset_part_m = VectorArray(far.rootMidChordOffsetFromOrig),
                    local_centroid_part_m = VectorArray(localCentroid),
                    mount_position_root_m = VectorArray(canonical.rootToCanonical.MultiplyPoint3x4(
                        root.partTransform.InverseTransformPoint(part.partTransform.position))),
                    part_com_root_m = VectorArray(canonical.rootToCanonical.MultiplyPoint3x4(
                        root.partTransform.InverseTransformPoint(partComWorld))),
                    centroid_root_m = VectorArray(canonical.rootToCanonical.MultiplyPoint3x4(
                        root.partTransform.InverseTransformPoint(worldCentroid))),
                    right_root = VectorArray(
                        canonical.rootToCanonical.MultiplyVector(
                            root.partTransform.InverseTransformDirection(part.partTransform.right)).normalized),
                    up_root = VectorArray(
                        canonical.rootToCanonical.MultiplyVector(
                            root.partTransform.InverseTransformDirection(part.partTransform.up)).normalized),
                    forward_root = VectorArray(
                        canonical.rootToCanonical.MultiplyVector(
                            root.partTransform.InverseTransformDirection(part.partTransform.forward)).normalized),
                    reference_deflection_deg = far.CurrentDeflection,
                    hinge_axis_root = VectorArray(
                        canonical.rootToCanonical.MultiplyVector(
                            root.partTransform.InverseTransformDirection(part.partTransform.right)).normalized),
                    direct_control = far.directControl,
                    deploy_angle_deg = far.deployAngle,
                    current_deflection_deg = far.CurrentDeflection,
                    far_control_module = nameof(FARControllableSurface),
                    control_surface_pivot_part = VectorArray(far.controlSurfacePivot),
                    control_transform_name = far.transformName,
                    pitch_axis_percent = far.pitchaxis,
                    yaw_axis_percent = far.yawaxis,
                    roll_axis_percent = far.rollaxis,
                    pitch_axis_due_to_aoa_percent = far.pitchaxisDueToAoA,
                    brake_rudder_percent = far.brakeRudder,
                    is_flap = far.isFlap,
                    is_spoiler = far.isSpoiler,
                    flap_deflection_level = far.flapDeflectionLevel,
                    max_flap_deflect_deg = Math.Abs(far.maxdeflectFlap),
                    dynamic_deflection = far.isDynamicDeflection,
                    dynamic_control_start_speed_mps = far.dynamicControlStartSpeed,
                    dynamic_control_exponent = far.exponent,
                    dynamic_min_control = far.minControl
                });
            }

            if (entries.Count == 0)
                throw new InvalidOperationException(
                    "No tagged grid fin with FARControllableSurface was found.");
            if (untaggedGridFinCount > 0)
            {
                Debug.Log("[FAR] FinFixed ignored " + untaggedGridFinCount +
                          " untagged grid-fin part(s); Part Tags select the fins to export.");
            }

            var document = new FinFixedDocument
            {
                craft_name = craftName,
                root_part_persistent_id = root.persistentId,
                physical_mass_kg = physicalMassKg,
                reference_com_root_m = VectorArray(
                    canonical.rootToCanonical.MultiplyPoint3x4(
                        (Vector3)referenceComRoot)),
                canonical_coordinate_frame =
                    "FAR canonical root frame: +Y longitudinal, +X toward gridfin_0, +Z toward gridfin_1; vectors use metres",
                canonical_transverse_x_root = VectorArray(canonical.xRoot),
                canonical_transverse_z_root = VectorArray(canonical.zRoot),
                canonical_frame_from_grid_fin_tags = canonical.fromGridFinTags,
                fins = entries.ToArray()
            };
            string directory = System.IO.Path.GetDirectoryName(path);
            if (!string.IsNullOrEmpty(directory))
                System.IO.Directory.CreateDirectory(directory);
            System.IO.File.WriteAllText(path,
                                        SerializeFinFixedDocument(document),
                                        new System.Text.UTF8Encoding(false));
        }

        private void ExportFinFixedJson()
        {
            try
            {
                Part root = EditorLogic.RootPart;
                List<Part> parts = EditorLogic.SortedShipList;
                if (root == null || parts == null)
                    throw new InvalidOperationException("No editor craft is loaded.");

                ExportState state = CaptureExportState();
                if (!ValidateExportState(state, out string stateError))
                    throw new InvalidOperationException(stateError);
                string directory = System.IO.Path.Combine(KSPUtil.ApplicationRootPath, "FAR_sweeps");
                System.IO.Directory.CreateDirectory(directory);
                string stem = ResolveExportStem();
                string path = System.IO.Path.Combine(directory, stem + "_fin_fixed.json");
                WriteFinFixedJson(path,
                                  state.craftName,
                                  root,
                                  parts,
                                  state.massTonnes * 1000,
                                  state.centerOfMassRoot);
                Debug.Log("[FAR] FinFixed exported -> " + path);
                ScreenMessages.PostScreenMessage("FAR FinFixed exported: " + System.IO.Path.GetFileName(path),
                                                 5f,
                                                 ScreenMessageStyle.UPPER_CENTER);
            }
            catch (Exception e)
            {
                Debug.LogError("[FAR] FinFixed export failed: " + e);
                ScreenMessages.PostScreenMessage("FAR FinFixed export failed: " + e.Message,
                                                 6f,
                                                 ScreenMessageStyle.UPPER_CENTER);
            }
        }

        private void ExportVoxelFixedJson()
        {
            try
            {
                Part root = EditorLogic.RootPart;
                List<Part> parts = EditorLogic.SortedShipList;
                EditorGUI editor = EditorGUI.Instance;
                if (root == null || parts == null)
                    throw new InvalidOperationException("No editor craft is loaded.");
                if (editor == null)
                    throw new InvalidOperationException("FAR editor GUI is not initialized.");
                if (editor.VoxelizationUpdateQueued ||
                    editor.VoxelizationInProgress ||
                    editor.VoxelizationResultPending)
                    throw new InvalidOperationException("FAR voxelization is not ready.");

                ExportState state = CaptureExportState();
                string directory = System.IO.Path.Combine(KSPUtil.ApplicationRootPath, "FAR_sweeps");
                System.IO.Directory.CreateDirectory(directory);
                string stem = ResolveExportStem();
                string path = System.IO.Path.Combine(directory, stem + "_voxel_fixed.json");
                editor.WriteVoxelFixedJson(path,
                                           state.craftName,
                                           root,
                                           state.massTonnes * 1000,
                                           state.centerOfMassRoot,
                                           parts);
                Debug.Log("[FAR] VoxelFixed exported -> " + path);
                ScreenMessages.PostScreenMessage("FAR VoxelFixed exported: " + System.IO.Path.GetFileName(path),
                                                 5f,
                                                 ScreenMessageStyle.UPPER_CENTER);
            }
            catch (Exception e)
            {
                Debug.LogError("[FAR] VoxelFixed export failed: " + e);
                ScreenMessages.PostScreenMessage("FAR VoxelFixed export failed: " + e.Message,
                                                 6f,
                                                 ScreenMessageStyle.UPPER_CENTER);
            }
        }

        private static PartModule FindModuleByTypeName(Part part, string typeName)
        {
            if (part == null)
                return null;
            for (int i = 0; i < part.Modules.Count; i++)
            {
                PartModule module = part.Modules[i];
                if (module != null && module.GetType().Name == typeName)
                    return module;
            }
            return null;
        }

        private void RequestFinVoxelRefresh(EditorGUI editor, string signature, List<Part> finParts)
        {
            foreach (Part finPart in finParts)
            {
                GeometryPartModule geometry = finPart.Modules.GetModule<GeometryPartModule>();
                if (geometry != null)
                    geometry.RebuildAllMeshData();
            }
            _finVoxelSignature = signature;
            _finVoxelRetryCount++;
            EditorGUI.RequestUpdateVoxel();
            _requiredFinVoxelGeneration = editor.VoxelizationRequestGeneration;
        }

        private bool GridFinGeometrySettled()
        {
            List<Part> parts = EditorLogic.SortedShipList;
            EditorGUI editor = EditorGUI.Instance;
            if (parts == null || editor == null)
                return false;
            if (editor.VoxelizationUpdateQueued ||
                editor.VoxelizationInProgress ||
                editor.VoxelizationResultPending)
                return false;

            var signature = new System.Text.StringBuilder();
            bool moving = false;
            var finParts = new List<Part>();
            foreach (Part part in parts)
            {
                if (part == null)
                    continue;
                bool namedGridFin = IsNamedGridFin(part);
                PartModule deployModule = FindModuleByTypeName(part, "ModuleDeployableAero");
                ModuleAnimateGeneric animation = part.Modules.GetModule<ModuleAnimateGeneric>();
                ModuleControlSurface surface = part.Modules.GetModule<ModuleControlSurface>();
                FARControllableSurface farSurface = part.Modules.GetModule<FARControllableSurface>();
                if (!namedGridFin &&
                    (deployModule == null || animation == null || surface == null && farSurface == null))
                    continue;

                finParts.Add(part);
                bool isMoving = animation != null && animation.IsMoving();
                moving |= isMoving;
                double currentAngle = farSurface != null
                                          ? farSurface.CurrentDeflection
                                          : surface != null ? surface.currentDeployAngle : double.NaN;
                signature.Append(part.persistentId).Append(':')
                         .Append(animation != null ? animation.animTime.ToString("G6", CultureInfo.InvariantCulture) : "missing")
                         .Append(':').Append(isMoving).Append(':')
                         .Append(!double.IsNaN(currentAngle)
                                     ? currentAngle.ToString("G6", CultureInfo.InvariantCulture)
                                     : "missing")
                         .Append(':').Append(surface != null && surface.deploy).Append(';');
            }

            if (finParts.Count == 0)
                return true;

            string current = signature.ToString();
            if (moving || current != _finGeometrySignature)
            {
                _finGeometrySignature = current;
                _finVoxelSignature = "";
                _requiredFinVoxelGeneration = -1;
                _finVoxelRetryCount = 0;
                _finVoxelFailureLogged = false;
                return false;
            }

            if (_finVoxelSignature != current)
            {
                RequestFinVoxelRefresh(editor, current, finParts);
                return false;
            }

            bool currentVoxel = _requiredFinVoxelGeneration >= 0 &&
                                editor.VoxelizationGeneration >= _requiredFinVoxelGeneration &&
                                editor.VoxelizationGeneration >= editor.VoxelizationRequestGeneration;
            if (currentVoxel)
            {
                _finVoxelRetryCount = 0;
                _finVoxelFailureLogged = false;
                return true;
            }

            // An idle generation gap means the worker failed before publishing a
            // result. Retry a bounded number of times instead of deadlocking the UI.
            if (_finVoxelRetryCount < 3)
            {
                RequestFinVoxelRefresh(editor, current, finParts);
                return false;
            }
            if (!_finVoxelFailureLogged)
            {
                _finVoxelFailureLogged = true;
                Debug.LogError("[FAR] grid-fin voxel refresh failed after 3 attempts");
            }
            return false;
        }

        private static int ReadIntField(PartModule module, string fieldName, int fallback)
        {
            if (module == null)
                return fallback;
            FieldInfo field = module.GetType().GetField(fieldName,
                                                        BindingFlags.Instance |
                                                        BindingFlags.Public |
                                                        BindingFlags.NonPublic);
            if (field == null)
                return fallback;
            try
            {
                return Convert.ToInt32(field.GetValue(module), CultureInfo.InvariantCulture);
            }
            catch
            {
                return fallback;
            }
        }

        private static ExportState CaptureExportState()
        {
            var state = new ExportState
            {
                craftName = EditorLogic.fetch?.ship?.shipName ?? "unknown",
                voxelGeneration = EditorGUI.Instance?.VoxelizationGeneration ?? -1,
                voxelRequestGeneration = EditorGUI.Instance?.VoxelizationRequestGeneration ?? -1,
                requiredVoxelGeneration = -1
            };
            Part root = EditorLogic.RootPart;
            List<Part> parts = EditorLogic.SortedShipList;
            if (root == null || parts == null)
                return state;

            Vector3d weightedCenter = Vector3d.zero;
            double totalMass = 0;
            for (int i = 0; i < parts.Count; i++)
            {
                Part part = parts[i];
                if (part == null)
                    continue;

                string partName = PartDisplayName(part);
                double partMass = part.mass;
                if (part.Resources.Count > 0)
                    partMass += part.GetResourceMass();
                bool physical = !FARAeroUtil.IsNonphysical(part);
                Vector3d worldCenter = part.transform.TransformPoint(part.CoMOffset);
                Vector3 localCenter = root.partTransform.InverseTransformPoint((Vector3)worldCenter);
                state.parts.Add(new ExportPartState
                {
                    index = i,
                    persistentId = part.persistentId,
                    name = partName,
                    physical = physical,
                    massTonnes = partMass,
                    centerOfMassRoot = new Vector3d(localCenter.x, localCenter.y, localCenter.z)
                });

                if (physical)
                {
                    weightedCenter += partMass * worldCenter;
                    totalMass += partMass;
                }

                foreach (PartResource resource in part.Resources)
                {
                    state.resources.Add(new ExportResourceState
                    {
                        partIndex = i,
                        persistentId = part.persistentId,
                        partName = partName,
                        resourceName = resource.resourceName,
                        amount = resource.amount,
                        maxAmount = resource.maxAmount
                    });
                }

                bool namedGridFin = IsNamedGridFin(part);
                PartModule deployModule = FindModuleByTypeName(part, "ModuleDeployableAero");
                ModuleAnimateGeneric fallbackAnimation = part.Modules.GetModule<ModuleAnimateGeneric>();
                ModuleControlSurface surface = part.Modules.GetModule<ModuleControlSurface>();
                FARControllableSurface farSurface = part.Modules.GetModule<FARControllableSurface>();
                if (!namedGridFin)
                    continue;

                int animationIndex = ReadIntField(deployModule, "DeployModuleIndex", -1);
                int deployTarget = ReadIntField(deployModule, "DeployModulePos", 1);
                ModuleAnimateGeneric animation = animationIndex >= 0 && animationIndex < part.Modules.Count
                                                     ? part.Modules[animationIndex] as ModuleAnimateGeneric
                                                     : fallbackAnimation;
                double deployScalar = animation != null ? animation.animTime : double.NaN;
                var fin = new ExportGridFinState
                {
                    partIndex = i,
                    persistentId = part.persistentId,
                    partName = partName,
                    deployScalar = deployScalar,
                    deployTarget = deployTarget,
                    deployed = deployModule != null &&
                               !double.IsNaN(deployScalar) &&
                               Math.Abs(deployScalar - deployTarget) <= 0.01,
                    animationMoving = animation != null && animation.IsMoving(),
                    stockDeploy = surface != null && surface.deploy,
                    currentAngleDeg = farSurface != null
                                          ? farSurface.CurrentDeflection
                                          : surface != null ? surface.currentDeployAngle : double.NaN,
                    authorityDeg = farSurface != null
                                       ? Math.Abs(farSurface.maxdeflect)
                                       : surface != null ? surface.ctrlSurfaceRange : double.NaN
                };
                state.gridFins.Add(fin);
            }

            state.massTonnes = totalMass;
            if (totalMass > 0)
            {
                Vector3d worldCenter = weightedCenter / totalMass;
                Vector3 localCenter = root.partTransform.InverseTransformPoint((Vector3)worldCenter);
                state.centerOfMassRoot = new Vector3d(localCenter.x, localCenter.y, localCenter.z);
            }
            return state;
        }

        private static bool ValidateExportState(ExportState state, out string error)
        {
            if (state.gridFins.Count == 0)
            {
                error = "no ModuleDeployableAero grid fins were detected";
                return false;
            }

            List<ExportGridFinState> badFins = state.gridFins.Where(f => !f.Ready).ToList();
            if (badFins.Count == 0)
            {
                error = null;
                return true;
            }

            string details = string.Join("; ", badFins.Take(4).Select(f =>
                f.partName + " deploy=" + f.deployScalar.ToString("G4", CultureInfo.InvariantCulture) +
                "/" + f.deployTarget.ToString(CultureInfo.InvariantCulture) +
                " angle=" + f.currentAngleDeg.ToString("G4", CultureInfo.InvariantCulture)));
            error = "grid fins must be fully extended and neutral: " + details;
            return false;
        }

        private static string CsvField(string value)
        {
            value ??= "";
            return value.IndexOfAny(new[] {',', '"', '\r', '\n'}) < 0
                       ? value
                       : "\"" + value.Replace("\"", "\"\"") + "\"";
        }

        private string ResolveExportStem()
        {
            string stem = Regex.Replace(_exportName ?? "", @"[^A-Za-z0-9_\-.]", "_");
            if (stem.EndsWith(".csv"))
                stem = stem.Substring(0, stem.Length - 4);
            if (string.IsNullOrEmpty(stem))
                stem = "sweep2d_" + DateTime.Now.ToString("yyyyMMdd_HHmmss",
                                                           CultureInfo.InvariantCulture);
            return stem;
        }

        private static void ClearPreviousExportSet(string exportStem)
        {
            string dir = System.IO.Path.Combine(KSPUtil.ApplicationRootPath, "FAR_sweeps");
            foreach (string suffix in new[] {".csv", "_pitch_moment.csv", "_yaw.csv", "_state.csv"})
            {
                string path = System.IO.Path.Combine(dir, exportStem + suffix);
                if (System.IO.File.Exists(path))
                    System.IO.File.Delete(path);
            }
        }

        private static double ParseNum(string s)
        {
            s = Regex.Replace(s ?? "", @"[^-?[0-9]*(\.[0-9]*)?]", "");
            return double.TryParse(s, System.Globalization.NumberStyles.Any,
                                   CultureInfo.InvariantCulture, out double v)
                       ? v
                       : 0.0;
        }

        // Run a full Mach x AoA grid sweep and write it to CSV.
        private void Run2DSweepAndExport()
        {
            try
            {
                SweepSim sim = simManager.SweepSim;
                if (!sim.IsReady())
                    return;

                GraphInputs mi = machSweepInputs, ai = aoASweepInputs;
                double machLow = ParseNum(mi.lowerBound), machHigh = ParseNum(mi.upperBound);
                int nMach = (int)Math.Max(1, Math.Ceiling(ParseNum(mi.numPts)));
                double aoaLow = ParseNum(ai.lowerBound), aoaHigh = ParseNum(ai.upperBound);
                int nAoa = (int)Math.Max(1, Math.Ceiling(ParseNum(ai.numPts)));

                GraphInputs active = isMachMode ? mi : ai;
                double pitch = ParseNum(active.pitchSetting).Clamp(-1, 1);
                CelestialBody body = bodySettingDropdown.ActiveSelection;
                if (!GridFinGeometrySettled())
                {
                    const string message = "FAR export waiting for grid-fin geometry and voxelization";
                    Debug.LogWarning("[FAR] " + message);
                    ScreenMessages.PostScreenMessage(message, 6f, ScreenMessageStyle.UPPER_CENTER);
                    return;
                }
                if (Math.Abs(pitch) > 1.0e-9 || active.flapSetting != 0 || active.spoilers)
                {
                    const string message = "FAR moment export requires pitch=0, flap=0, spoilers=false";
                    Debug.LogWarning("[FAR] " + message);
                    ScreenMessages.PostScreenMessage(message, 6f, ScreenMessageStyle.UPPER_CENTER);
                    return;
                }

                ExportState exportState = CaptureExportState();
                exportState.requiredVoxelGeneration = _requiredFinVoxelGeneration;
                if (!ValidateExportState(exportState, out string stateError))
                {
                    Debug.LogWarning("[FAR] 2D sweep blocked: " + stateError);
                    ScreenMessages.PostScreenMessage("FAR export blocked: extend and neutral grid fins",
                                                     7f,
                                                     ScreenMessageStyle.UPPER_CENTER);
                    return;
                }

                string exportStem = ResolveExportStem();
                if (string.IsNullOrEmpty(_exportName))
                    _exportName = exportStem;

                // Mach axis: the dense Mach-sweep range PLUS integer Mach 4..8 (the
                // high-Mach descent plateau, where the transonic detail of 0..3 is wasted).
                var machVals = new List<double>();
                for (int i = 0; i < nMach; i++)
                    machVals.Add(nMach <= 1 ? machLow : machLow + (machHigh - machLow) * i / (nMach - 1));
                foreach (double mx in new[] {4.0, 5.0, 6.0, 7.0, 8.0})
                    if (mx > machHigh + 1.0e-6)
                        machVals.Add(mx);

                // AoA axis: the AoA-sweep range (nose-first, e.g. 0..25) PLUS the base-first
                // band 155..180 deg -- matching the two bands of the post2 aero table. FAR's
                // GetClCdCmSteady is voxel-based, so high AoA is valid even though the 1D UI
                // clamps to 90.
                var aoaVals = new List<double>();
                for (int i = 0; i < nAoa; i++)
                    aoaVals.Add(nAoa <= 1 ? aoaLow : aoaLow + (aoaHigh - aoaLow) * i / (nAoa - 1));
                int nBase = (int)Math.Max(2, Math.Ceiling(25.0 / Math.Max(1.0, aoaHigh - aoaLow) * nAoa));
                for (int i = 0; i < nBase; i++)
                    aoaVals.Add(155.0 + 25.0 * i / (nBase - 1));

                List<double[]> rows = sim.Sweep2D(machVals, aoaVals, pitch, active.flapSetting,
                                                  active.spoilers, body);
                double pitchSRef = sim.LastRefArea;
                double pitchCRef = sim.LastRefLength;
                var pitchMomentRows = sim.LastPitchMomentRows.Select(r => (double[])r.Clone()).ToList();
                ClearPreviousExportSet(exportStem);
                if (!Export2DCsv(rows, machVals[0], machVals[machVals.Count - 1], machVals.Count,
                                 aoaVals[0], aoaVals[aoaVals.Count - 1], aoaVals.Count,
                                 pitch, active, body, pitchSRef, pitchCRef))
                    return;
                ExportPitchMomentCsv(pitchMomentRows, exportStem, body);

                var betaVals = new List<double>();
                int nBeta = Math.Max(3, 2 * nBase - 1);
                for (int i = 0; i < nBeta; i++)
                    betaVals.Add(-25.0 + 50.0 * i / (nBeta - 1));

                List<double[]> yawRows = sim.Sweep2DYaw(machVals, betaVals, 0, false, body);
                ExportYawMomentCsv(yawRows, exportStem, body, betaVals[0], betaVals[betaVals.Count - 1]);
                ExportStateCsv(exportState, exportStem, pitchSRef, pitchCRef);
            }
            catch (Exception e) { Debug.LogError("[FAR] 2D sweep failed: " + e); }
        }

        private bool Export2DCsv(List<double[]> rows, double machLow, double machHigh, int nMach,
                                 double aoaLow, double aoaHigh, int nAoa, double pitch,
                                 GraphInputs input, CelestialBody body, double sRef, double lRef)
        {
            try
            {
                if (rows == null || rows.Count == 0)
                    return false;
                CultureInfo ci = CultureInfo.InvariantCulture;
                var sb = new System.Text.StringBuilder();

                sb.Append("# FAR 2D sweep (Mach x AoA)")
                  .Append(",body=").Append(body != null ? body.bodyName : "?")
                  .Append(",Sref_m2=").Append(sRef.ToString("G6", ci))
                  .Append(",Lref_m=").Append(lRef.ToString("G6", ci))
                  .Append(",mach=[").Append(machLow.ToString(ci)).Append("..")
                  .Append(machHigh.ToString(ci)).Append("]/").Append(nMach)
                  .Append(",aoa_deg=[").Append(aoaLow.ToString(ci)).Append("..")
                  .Append(aoaHigh.ToString(ci)).Append("]/").Append(nAoa)
                  .Append(",pitchCtrl=").Append(pitch.ToString(ci))
                  .Append(",flap=").Append(input.flapSetting.ToString(ci))
                  .Append(",spoilers=").Append(input.spoilers).Append('\n');

                sb.Append("mach,aoa_deg,cl,cd,cm,LD\n");
                foreach (double[] r in rows)
                    sb.Append(r[0].ToString(ci)).Append(',').Append(r[1].ToString(ci)).Append(',')
                      .Append(r[2].ToString(ci)).Append(',').Append(r[3].ToString(ci)).Append(',')
                      .Append(r[4].ToString(ci)).Append(',').Append(r[5].ToString(ci)).Append('\n');

                string dir = System.IO.Path.Combine(KSPUtil.ApplicationRootPath, "FAR_sweeps");
                System.IO.Directory.CreateDirectory(dir);
                // Custom base name from the GUI (sanitized); fall back to a timestamp.
                string baseName = Regex.Replace(_exportName ?? "", @"[^A-Za-z0-9_\-.]", "_");
                if (string.IsNullOrEmpty(baseName))
                    baseName = "sweep2d_" + DateTime.Now.ToString("yyyyMMdd_HHmmss", ci);
                string fname = baseName.EndsWith(".csv") ? baseName : baseName + ".csv";
                string path = System.IO.Path.Combine(dir, fname);
                System.IO.File.WriteAllText(path, sb.ToString());

                Debug.Log("[FAR] 2D sweep exported -> " + path + " (" + rows.Count + " rows)");
                ScreenMessages.PostScreenMessage("FAR 2D sweep exported: " + fname + " (" +
                                                 rows.Count + " pts)", 6f,
                                                 ScreenMessageStyle.UPPER_CENTER);
                return true;
            }
            catch (Exception e)
            {
                Debug.LogError("[FAR] 2D export failed: " + e);
                return false;
            }
        }

        private static void ExportPitchMomentCsv(IReadOnlyList<double[]> rows,
                                                 string exportStem,
                                                 CelestialBody body)
        {
            if (rows == null || rows.Count == 0)
                return;

            CultureInfo ci = CultureInfo.InvariantCulture;
            var sb = new System.Text.StringBuilder();
            sb.Append("# FAR pitch moment companion")
              .Append(",body=").Append(body != null ? body.bodyName : "?")
              .Append(",flow=alpha sweep,bias_reference_deg=180")
              .Append(",legacy_file=").Append(exportStem).Append(".csv\n");
            sb.Append("mach,aoa_deg,cm,sref_m2,cref_m,cm_cref_m,cm_sref_cref_m3\n");
            foreach (double[] r in rows)
            {
                sb.Append(r[0].ToString(ci)).Append(',').Append(r[1].ToString(ci)).Append(',')
                  .Append(r[2].ToString(ci)).Append(',').Append(r[3].ToString(ci)).Append(',')
                  .Append(r[4].ToString(ci)).Append(',').Append(r[5].ToString(ci)).Append(',')
                  .Append((r[3] * r[5]).ToString(ci)).Append('\n');
            }

            string dir = System.IO.Path.Combine(KSPUtil.ApplicationRootPath, "FAR_sweeps");
            System.IO.Directory.CreateDirectory(dir);
            string path = System.IO.Path.Combine(dir, exportStem + "_pitch_moment.csv");
            System.IO.File.WriteAllText(path, sb.ToString());
            Debug.Log("[FAR] pitch moment companion exported -> " + path + " (" + rows.Count + " rows)");
        }

        private static void ExportYawMomentCsv(IReadOnlyList<double[]> rows,
                                               string exportStem,
                                               CelestialBody body,
                                               double betaLow,
                                               double betaHigh)
        {
            if (rows == null || rows.Count == 0)
                return;

            CultureInfo ci = CultureInfo.InvariantCulture;
            var sb = new System.Text.StringBuilder();
            sb.Append("# FAR yaw moment sweep (Mach x beta)")
              .Append(",body=").Append(body != null ? body.bodyName : "?")
              .Append(",alpha_deg=180,beta_deg=[").Append(betaLow.ToString(ci)).Append("..")
              .Append(betaHigh.ToString(ci)).Append(']')
              .Append(",pitchCtrl=0,flap=0,spoilers=False")
              .Append(",bias_reference_beta_deg=0")
              .Append(",sign=cn_bref_m=-torque_body_up_over_qS\n");
            sb.Append("mach,beta_deg,cy,cd,cn,croll,cl,cm,sref_m2,bref_m,cn_bref_m,cn_sref_bref_m3\n");
            foreach (double[] r in rows)
            {
                sb.Append(r[0].ToString(ci)).Append(',').Append(r[1].ToString(ci)).Append(',')
                  .Append(r[2].ToString(ci)).Append(',').Append(r[3].ToString(ci)).Append(',')
                  .Append(r[4].ToString(ci)).Append(',').Append(r[5].ToString(ci)).Append(',')
                  .Append(r[6].ToString(ci)).Append(',').Append(r[7].ToString(ci)).Append(',')
                  .Append(r[8].ToString(ci)).Append(',').Append(r[9].ToString(ci)).Append(',')
                  .Append(r[10].ToString(ci)).Append(',')
                  .Append((r[8] * r[10]).ToString(ci)).Append('\n');
            }

            string dir = System.IO.Path.Combine(KSPUtil.ApplicationRootPath, "FAR_sweeps");
            System.IO.Directory.CreateDirectory(dir);
            string path = System.IO.Path.Combine(dir, exportStem + "_yaw.csv");
            System.IO.File.WriteAllText(path, sb.ToString());
            Debug.Log("[FAR] yaw moment sweep exported -> " + path + " (" + rows.Count + " rows)");
        }

        private static void AppendStateRow(System.Text.StringBuilder sb,
                                           string record,
                                           int partIndex,
                                           uint persistentId,
                                           string partName,
                                           string name,
                                           string value,
                                           string maxValue,
                                           string unit,
                                           string state)
        {
            sb.Append(CsvField(record)).Append(',')
              .Append(partIndex >= 0 ? partIndex.ToString(CultureInfo.InvariantCulture) : "").Append(',')
              .Append(persistentId != 0 ? persistentId.ToString(CultureInfo.InvariantCulture) : "").Append(',')
              .Append(CsvField(partName)).Append(',').Append(CsvField(name)).Append(',')
              .Append(CsvField(value)).Append(',').Append(CsvField(maxValue)).Append(',')
              .Append(CsvField(unit)).Append(',').Append(CsvField(state)).Append('\n');
        }

        private static void ExportStateCsv(ExportState exportState,
                                           string exportStem,
                                           double pitchSRef,
                                           double pitchCRef)
        {
            CultureInfo ci = CultureInfo.InvariantCulture;
            var sb = new System.Text.StringBuilder();
            sb.Append("# FAR editor configuration used for ").Append(exportStem).Append("\n");
            sb.Append("record,part_index,persistent_id,part_name,name,value,max_value,unit,state\n");
            AppendStateRow(sb, "summary", -1, 0, "", "craft", exportState.craftName, "", "", "");
            AppendStateRow(sb, "summary", -1, 0, "", "facility",
                           EditorDriver.editorFacility.ToString(), "", "", "");
            AppendStateRow(sb, "summary", -1, 0, "", "part_count",
                           exportState.parts.Count.ToString(ci), "", "", "");
            AppendStateRow(sb, "summary", -1, 0, "", "physical_mass",
                           (exportState.massTonnes * 1000).ToString(ci), "", "kg", "");
            AppendStateRow(sb, "summary", -1, 0, "", "com_root_x",
                           exportState.centerOfMassRoot.x.ToString(ci), "", "m", "");
            AppendStateRow(sb, "summary", -1, 0, "", "com_root_y",
                           exportState.centerOfMassRoot.y.ToString(ci), "", "m", "");
            AppendStateRow(sb, "summary", -1, 0, "", "com_root_z",
                           exportState.centerOfMassRoot.z.ToString(ci), "", "m", "");
            AppendStateRow(sb, "summary", -1, 0, "", "pitch_sref",
                           pitchSRef.ToString(ci), "", "m2", "");
            AppendStateRow(sb, "summary", -1, 0, "", "pitch_cref_at_180",
                           pitchCRef.ToString(ci), "", "m", "");
            AppendStateRow(sb, "summary", -1, 0, "", "grid_fin_count",
                           exportState.gridFins.Count.ToString(ci), "", "", "");
            AppendStateRow(sb, "summary", -1, 0, "", "voxel_generation",
                           exportState.voxelGeneration.ToString(ci), "", "", "complete");
            AppendStateRow(sb, "summary", -1, 0, "", "voxel_request_generation",
                           exportState.voxelRequestGeneration.ToString(ci), "", "", "requested");
            AppendStateRow(sb, "summary", -1, 0, "", "required_voxel_generation",
                           exportState.requiredVoxelGeneration.ToString(ci), "", "", "complete");

            foreach (ExportPartState part in exportState.parts)
            {
                string physical = part.physical ? "physical" : "nonphysical";
                AppendStateRow(sb, "part", part.index, part.persistentId, part.name, "mass",
                               (part.massTonnes * 1000).ToString(ci), "", "kg", physical);
                AppendStateRow(sb, "part", part.index, part.persistentId, part.name, "com_root_x",
                               part.centerOfMassRoot.x.ToString(ci), "", "m", physical);
                AppendStateRow(sb, "part", part.index, part.persistentId, part.name, "com_root_y",
                               part.centerOfMassRoot.y.ToString(ci), "", "m", physical);
                AppendStateRow(sb, "part", part.index, part.persistentId, part.name, "com_root_z",
                               part.centerOfMassRoot.z.ToString(ci), "", "m", physical);
            }

            foreach (ExportResourceState resource in exportState.resources)
            {
                AppendStateRow(sb, "resource", resource.partIndex, resource.persistentId,
                               resource.partName, resource.resourceName,
                               resource.amount.ToString(ci), resource.maxAmount.ToString(ci),
                               "KSP_unit", "");
            }

            foreach (ExportGridFinState fin in exportState.gridFins)
            {
                string ready = fin.Ready ? "ready" : "not_ready";
                AppendStateRow(sb, "grid_fin", fin.partIndex, fin.persistentId, fin.partName,
                               "deploy_scalar", fin.deployScalar.ToString(ci),
                               fin.deployTarget.ToString(ci), "fraction", ready);
                AppendStateRow(sb, "grid_fin", fin.partIndex, fin.persistentId, fin.partName,
                               "animation_moving", fin.animationMoving.ToString(),
                               "False", "", ready);
                AppendStateRow(sb, "grid_fin", fin.partIndex, fin.persistentId, fin.partName,
                               "current_control_angle", fin.currentAngleDeg.ToString(ci),
                               "0", "deg", fin.Neutral ? "neutral" : "not_neutral");
                AppendStateRow(sb, "grid_fin", fin.partIndex, fin.persistentId, fin.partName,
                               "stock_deploy", fin.stockDeploy.ToString(), "False", "", ready);
                AppendStateRow(sb, "grid_fin", fin.partIndex, fin.persistentId, fin.partName,
                               "authority", fin.authorityDeg.ToString(ci), "", "deg", ready);
            }

            string dir = System.IO.Path.Combine(KSPUtil.ApplicationRootPath, "FAR_sweeps");
            System.IO.Directory.CreateDirectory(dir);
            string path = System.IO.Path.Combine(dir, exportStem + "_state.csv");
            System.IO.File.WriteAllText(path, sb.ToString());
            Debug.Log("[FAR] export configuration state -> " + path);
            ScreenMessages.PostScreenMessage("FAR pitch/yaw/state export complete: " + exportStem,
                                             7f,
                                             ScreenMessageStyle.UPPER_CENTER);
        }

        private void AddZeroMarks(string key, double[] x, double[] y, double ysize, Color color)
        {
            int j = 0;

            var xv_yvPairs = new List<double>();

            for (int i = 0; i < y.Length - 1; i++)
            {
                if (Math.Sign(y[i]) == Math.Sign(y[i + 1]))
                    continue;

                double xv = x[i] + Math.Abs(y[i]) * (x[i + 1] - x[i]) / Math.Abs(y[i + 1] - y[i]);
                double yv = ysize * 3 / 275;
                xv_yvPairs.Add(xv);
                xv_yvPairs.Add(yv);
            }

            if (xv_yvPairs.Count >= 5)
                return;
            for (int i = 0; i < xv_yvPairs.Count; i += 2)
                _graph.AddLine(key + j++,
                               new[] {xv_yvPairs[i], xv_yvPairs[i]},
                               new[] {-xv_yvPairs[i + 1], xv_yvPairs[i + 1]},
                               color,
                               1,
                               false);
        }

        private class GraphInputs
        {
            public string lowerBound;
            public string upperBound;
            public string numPts;
            public int flapSetting;
            public string pitchSetting;
            public string otherInput;
            public bool spoilers;
        }
    }
}
