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
                string identity = (part.name ?? "") + " " + PartDisplayName(part);
                bool namedGridFin = identity.IndexOf("grid", StringComparison.OrdinalIgnoreCase) >= 0 &&
                                    identity.IndexOf("fin", StringComparison.OrdinalIgnoreCase) >= 0;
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

                string identity = (part.name ?? "") + " " + partName;
                bool namedGridFin = identity.IndexOf("grid", StringComparison.OrdinalIgnoreCase) >= 0 &&
                                    identity.IndexOf("fin", StringComparison.OrdinalIgnoreCase) >= 0;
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
