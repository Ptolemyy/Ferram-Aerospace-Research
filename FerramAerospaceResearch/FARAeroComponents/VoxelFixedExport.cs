using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using FerramAerospaceResearch.FARPartGeometry;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    internal sealed class VoxelFixedExportData
    {
        public int formatVersion = 5;
        public string exportSource;
        public string craftName;
        public uint rootPartPersistentId;
        public double physicalMassKg;
        public double[] referenceComRoot;
        public string coordinateFrame;
        public double[] canonicalTransverseXRoot;
        public double[] canonicalTransverseZRoot;
        public bool canonicalFrameFromGridFinTags;
        public VoxelGridExportData grid;
        public VoxelPartExportData[] parts;
        public VoxelCrossSectionExportData[] crossSections;
        public VoxelAeroModelExportData aeroModel;
        public VoxelAeroSectionExportData[] rawAeroSections;
        // Optional metadata; geometry remains version 5. The export describes
        // the instantaneous, coherent rebuild-start shape, not a nominal craft.
        public double? geometryCaptureUtS;
    }

    internal sealed class VoxelPartExportData
    {
        public uint persistentId;
        public string partTag;
        public string internalName;
        public string displayName;
        public string category;
        public bool isWing;
        public bool isGridFin;
        public bool isIntake;
        public bool isEngine;
        public bool isFuselage;
        public bool hasFarAeroModule;
        public bool isPhysicsless;
        public bool hasAeroForceModifier;
        public uint parentPersistentId;
        public double bodyLiftMultiplier;
        public double[] positionRoot;
        public double[] comRoot;
        public bool comVariable;
        public double dryMassKg;
        public double resourceMassKg;
        public double resourceCapacityKg;
        public double physicsMassKg;
        public double rigidbodyMassKg;
        public double[] inertiaReferenceRoot;
        // Principal Rigidbody inertia transformed into the FAR canonical root
        // frame and converted from KSP tonnes*m^2 to kg*m^2.  Optional for
        // backwards compatibility with older VoxelFixed files.
        public double[] intrinsicInertiaRoot;
        public bool intrinsicInertiaValid;
        public string[] resourceNames;
        public double[] rightRoot;
        public double[] upRoot;
        public double[] forwardRoot;
        public double currentDeflectionDeg;
        public double referenceDeflectionDeg;
        public double[] hingeAxisRoot;
    }

    internal sealed class VoxelCrossSectionExportData
    {
        public int index;
        public string stableId;
        public bool terminalCap;
        public double area;
        public double[] centroidRoot;
        public double secondAreaDerivative;
        public double flatnessRatio;
        public double[] flatNormalRoot;
        public double cpSonicForward;
        public double cpSonicBackward;
        public VoxelCrossSectionPartExportData[] parts;
    }

    internal sealed class VoxelCrossSectionPartExportData
    {
        public uint persistentId;
        public double[] sideAreas;
        public double exposedAreaCount;
        public double crossSectionalAreaCount;
    }

    internal sealed class VoxelAeroModelExportData
    {
        public double length;
        public double sectionThickness;
        public double maxCrossSectionArea;
        public double criticalMach;
        public double sonicDragArea;
        public double[] mainAxisRoot;
        public double[] canonicalTransverseXRoot;
        public double[] canonicalTransverseZRoot;
        public bool canonicalFrameFromGridFinTags;
        public double gridFinReferenceAngleDeg;
        public double referenceTemperature = 288.0;
        public double referenceViscosity = 1.7894e-5;
        public VoxelAeroSectionExportData[] sections;
    }

    internal sealed class VoxelAeroSectionExportData
    {
        public double potentialFlowNormalForce;
        public double viscousCrossflowDrag;
        public double flatnessRatio;
        public double inverseFlatnessRatio;
        public double hypersonicMomentForward;
        public double hypersonicMomentBackward;
        public double diameter;
        public double mergeFactor;
        public string stableId;
        public int rawStartIndex;
        public int rawCount;
        public bool terminalCap;
        public double[] normalRoot;
        public double[][] pressureForwardCurve;
        public double[][] pressureBackwardCurve;
        public double[][] skinFrictionCurve;
        public VoxelAeroPartDataExportData[] parts;
    }

    internal sealed class VoxelAeroPartDataExportData
    {
        public uint persistentId;
        public string component;
        public double[] applicationPointRoot;
        public double[] xReferenceRoot;
        public double[] normalReferenceRoot;
        public double dragFactor;
    }

    internal readonly struct VoxelPartExportFrame
    {
        private readonly uint persistentId;
        private readonly string component;
        private readonly Matrix4x4 partToRoot;

        internal VoxelPartExportFrame(uint id, string component, Matrix4x4 partToRoot)
        {
            persistentId = id;
            this.component = component;
            this.partToRoot = partToRoot;
        }

        internal VoxelAeroPartDataExportData Export(
            Vector3 point, Vector3 axis, Vector3 normal, float dragFactor)
        {
            return new VoxelAeroPartDataExportData
            {
                persistentId = persistentId,
                component = component,
                applicationPointRoot = Array(partToRoot.MultiplyPoint3x4(point)),
                xReferenceRoot = Array(partToRoot.MultiplyVector(axis).normalized),
                normalReferenceRoot = Array(partToRoot.MultiplyVector(normal).normalized),
                dragFactor = dragFactor
            };
        }

        internal static bool MatchesPose(VoxelPartExportData saved, Matrix4x4 current)
        {
            // Common world translation/rotation cancels before this check.
            // Reject relative flex/animation: retry a fresh coherent snapshot.
            const double positionToleranceM = 0.005;
            const double axisTolerance = 0.0008726646; // chord of 0.05 degrees
            return Close(saved.positionRoot, current.MultiplyPoint3x4(Vector3.zero), positionToleranceM)
                && Close(saved.rightRoot, current.MultiplyVector(Vector3.right).normalized, axisTolerance)
                && Close(saved.upRoot, current.MultiplyVector(Vector3.up).normalized, axisTolerance)
                && Close(saved.forwardRoot, current.MultiplyVector(Vector3.forward).normalized, axisTolerance);
        }

        private static bool Close(double[] expected, Vector3 actual, double tolerance)
        {
            if (expected == null || expected.Length != 3) return false;
            double x = expected[0] - actual.x;
            double y = expected[1] - actual.y;
            double z = expected[2] - actual.z;
            double squared = x * x + y * y + z * z;
            return !double.IsNaN(squared) && squared <= tolerance * tolerance;
        }

        private static double[] Array(Vector3 value)
        {
            return new[] {(double)value.x, value.y, value.z};
        }
    }

    internal static class VoxelFixedJsonWriter
    {
        private static readonly CultureInfo Invariant = CultureInfo.InvariantCulture;

        internal static void Write(string path, VoxelFixedExportData data)
        {
            if (data == null || data.grid == null || data.aeroModel == null)
                throw new ArgumentException("Voxel fixed export data is incomplete.", nameof(data));

            using var writer = new StreamWriter(path, false, new System.Text.UTF8Encoding(false), 1 << 16);
            writer.Write("{\n");
            Property(writer, "format_version", data.formatVersion, true);
            Property(writer, "export_source", data.exportSource ?? "editor", true);
            if (data.geometryCaptureUtS.HasValue)
            {
                Property(writer, "geometry_snapshot", "instantaneous_rebuild_start", true);
                Property(writer, "geometry_capture_ut_s", data.geometryCaptureUtS.Value, true);
            }
            Property(writer, "craft_name", data.craftName, true);
            Property(writer, "root_part_persistent_id", data.rootPartPersistentId, true);
            Property(writer, "physical_mass_kg", data.physicalMassKg, true);
            VectorProperty(writer, "reference_com_root_m", data.referenceComRoot, true);
            Property(writer, "coordinate_frame", data.coordinateFrame ?? "KSP canonical root-part frame", true);
            VectorProperty(writer, "canonical_transverse_x_root", data.canonicalTransverseXRoot, true);
            VectorProperty(writer, "canonical_transverse_z_root", data.canonicalTransverseZRoot, true);
            Property(writer, "canonical_frame_from_grid_fin_tags", data.canonicalFrameFromGridFinTags, true);
            WriteGrid(writer, data.grid);
            writer.Write(",\n");
            WriteParts(writer, data.parts ?? Array.Empty<VoxelPartExportData>());
            writer.Write(",\n");
            WriteCrossSections(writer, data.crossSections ?? Array.Empty<VoxelCrossSectionExportData>());
            writer.Write(",\n");
            WriteAeroModel(writer, data.aeroModel);
            writer.Write(",\n");
            WriteRawAeroSections(writer, data.rawAeroSections ?? Array.Empty<VoxelAeroSectionExportData>());
            writer.Write("\n}\n");
        }

        private static void WriteGrid(StreamWriter writer, VoxelGridExportData grid)
        {
            writer.Write("\"grid\":{\n");
            Property(writer, "element_size_m", grid.elementSize, true);
            VectorProperty(writer, "origin_cell_center_root_m", grid.originRoot, true);
            writer.Write("\"axes_root\":[");
            WriteDoubleArray(writer, grid.axesRoot?[0] ?? new[] {1.0, 0.0, 0.0});
            writer.Write(',');
            WriteDoubleArray(writer, grid.axesRoot?[1] ?? new[] {0.0, 1.0, 0.0});
            writer.Write(',');
            WriteDoubleArray(writer, grid.axesRoot?[2] ?? new[] {0.0, 0.0, 1.0});
            writer.Write("],\n");
            IntArrayProperty(writer, "dimensions", grid.dimensions, true);
            Property(writer, "linear_index_order", "i + nx * (j + ny * k)", true);
            Property(writer, "total_voxel_count", grid.totalVoxelCount, true);
            Property(writer, "active_voxel_count", grid.activeVoxelCount, true);
            Property(writer, "occupancy_rle_schema", "[occupied_0_or_1, run_length]", true);
            writer.Write("\"occupancy_rle\":[");
            for (int i = 0; i < grid.occupancyRle.Count; i++)
            {
                if (i > 0)
                    writer.Write(',');
                WriteIntArray(writer, grid.occupancyRle[i]);
            }
            writer.Write("],\n");
            writer.Write("\"face_order\":[\"+x\",\"-x\",\"+y\",\"-y\",\"+z\",\"-z\"],\n");
            writer.Write("\"face_normals_root\":[");
            double[][] axes = grid.axesRoot ?? new[]
            {
                new[] {1.0, 0.0, 0.0},
                new[] {0.0, 1.0, 0.0},
                new[] {0.0, 0.0, 1.0}
            };
            for (int axis = 0; axis < 3; axis++)
            {
                if (axis > 0)
                    writer.Write(',');
                WriteDoubleArray(writer, axes[axis]);
                writer.Write(',');
                WriteDoubleArray(writer, new[] {-axes[axis][0], -axes[axis][1], -axes[axis][2]});
            }
            writer.Write("],\n");
            Property(writer, "face_mask_schema", "bits 0..5 use face_order; exposed_face_areas_m2 are projected areas on those axes", true);
            writer.Write("\"active_voxels\":[\n");
            for (int i = 0; i < grid.activeVoxels.Count; i++)
            {
                VoxelCellExportData cell = grid.activeVoxels[i];
                if (i > 0)
                    writer.Write(",\n");
                writer.Write('{');
                InlineProperty(writer, "linear_index", cell.linearIndex, true);
                InlineIntArrayProperty(writer, "grid_index", cell.gridIndex, true);
                InlineVectorProperty(writer, "center_root_m", cell.centerRoot, true);
                InlineProperty(writer, "occupancy_fraction", cell.occupancyFraction, true);
                InlineProperty(writer, "part_persistent_id", cell.partPersistentId, true);
                InlineProperty(writer, "exposed_face_mask", cell.exposedFaceMask, true);
                InlineVectorProperty(writer, "exposed_face_areas_m2", cell.exposedFaceAreas, true);
                InlineVectorProperty(writer, "projected_areas_m2", cell.exposedFaceAreas, true);
                InlineVectorProperty(writer, "surface_normal_area_root_m2", cell.surfaceNormalAreaRoot, false);
                writer.Write('}');
            }
            writer.Write("\n]}");
        }

        private static void WriteParts(StreamWriter writer, VoxelPartExportData[] parts)
        {
            writer.Write("\"parts\":[\n");
            for (int i = 0; i < parts.Length; i++)
            {
                if (i > 0)
                    writer.Write(",\n");
                VoxelPartExportData part = parts[i];
                writer.Write('{');
                InlineProperty(writer, "persistent_id", part.persistentId, true);
                InlineProperty(writer, "part_tag", part.partTag, true);
                InlineProperty(writer, "internal_name", part.internalName, true);
                InlineProperty(writer, "display_name", part.displayName, true);
                InlineProperty(writer, "category", part.category, true);
                InlineProperty(writer, "is_wing", part.isWing, true);
                InlineProperty(writer, "is_grid_fin", part.isGridFin, true);
                InlineProperty(writer, "is_intake", part.isIntake, true);
                InlineProperty(writer, "is_engine", part.isEngine, true);
                InlineProperty(writer, "is_fuselage", part.isFuselage, true);
                InlineProperty(writer, "has_far_aero_module", part.hasFarAeroModule, true);
                InlineProperty(writer, "is_physicsless", part.isPhysicsless, true);
                InlineProperty(writer, "has_aero_force_modifier", part.hasAeroForceModifier, true);
                InlineProperty(writer, "parent_persistent_id", part.parentPersistentId, true);
                InlineProperty(writer, "body_lift_multiplier", part.bodyLiftMultiplier, true);
                InlineVectorProperty(writer, "position_root_m", part.positionRoot, true);
                InlineVectorProperty(writer, "com_root_m", part.comRoot, true);
                InlineProperty(writer, "com_variable", part.comVariable, true);
                InlineProperty(writer, "dry_mass_kg", part.dryMassKg, true);
                InlineProperty(writer, "resource_mass_kg", part.resourceMassKg, true);
                InlineProperty(writer, "resource_capacity_kg", part.resourceCapacityKg, true);
                InlineProperty(writer, "physics_mass_kg", part.physicsMassKg, true);
                InlineProperty(writer, "rigidbody_mass_kg", part.rigidbodyMassKg, true);
                InlineVectorProperty(writer, "inertia_reference_root_m", part.inertiaReferenceRoot, true);
                if (part.intrinsicInertiaValid && part.intrinsicInertiaRoot != null)
                    InlineVectorProperty(writer, "intrinsic_inertia_root_kg_m2", part.intrinsicInertiaRoot, true);
                InlineProperty(writer, "intrinsic_inertia_valid", part.intrinsicInertiaValid, true);
                InlineStringArrayProperty(writer, "resource_names", part.resourceNames, true);
                InlineVectorProperty(writer, "right_root", part.rightRoot, true);
                InlineVectorProperty(writer, "up_root", part.upRoot, true);
                InlineVectorProperty(writer, "forward_root", part.forwardRoot, true);
                InlineProperty(writer, "current_deflection_deg", part.currentDeflectionDeg, true);
                InlineProperty(writer, "reference_deflection_deg", part.referenceDeflectionDeg, true);
                InlineVectorProperty(writer, "hinge_axis_root", part.hingeAxisRoot, false);
                writer.Write('}');
            }
            writer.Write("\n]");
        }

        private static void WriteCrossSections(StreamWriter writer, VoxelCrossSectionExportData[] sections)
        {
            writer.Write("\"cross_sections\":[\n");
            for (int i = 0; i < sections.Length; i++)
            {
                if (i > 0)
                    writer.Write(",\n");
                VoxelCrossSectionExportData section = sections[i];
                writer.Write('{');
                InlineProperty(writer, "index", section.index, true);
                InlineProperty(writer, "stable_id", section.stableId, true);
                InlineProperty(writer, "terminal_cap", section.terminalCap, true);
                InlineProperty(writer, "area_m2", section.area, true);
                InlineVectorProperty(writer, "centroid_root_m", section.centroidRoot, true);
                InlineProperty(writer, "second_area_derivative", section.secondAreaDerivative, true);
                InlineProperty(writer, "flatness_ratio", section.flatnessRatio, true);
                InlineVectorProperty(writer, "flat_normal_root", section.flatNormalRoot, true);
                InlineProperty(writer, "cp_sonic_forward", section.cpSonicForward, true);
                InlineProperty(writer, "cp_sonic_backward", section.cpSonicBackward, true);
                writer.Write("\"parts\":[");
                VoxelCrossSectionPartExportData[] sectionParts = section.parts ?? Array.Empty<VoxelCrossSectionPartExportData>();
                for (int j = 0; j < sectionParts.Length; j++)
                {
                    if (j > 0)
                        writer.Write(',');
                    VoxelCrossSectionPartExportData part = sectionParts[j];
                    writer.Write('{');
                    InlineProperty(writer, "persistent_id", part.persistentId, true);
                    InlineVectorProperty(writer, "side_areas_m2", part.sideAreas, true);
                    InlineProperty(writer, "exposed_area_count", part.exposedAreaCount, true);
                    InlineProperty(writer, "cross_sectional_area_count", part.crossSectionalAreaCount, false);
                    writer.Write('}');
                }
                writer.Write("]}");
            }
            writer.Write("\n]");
        }

        private static void WriteAeroModel(StreamWriter writer, VoxelAeroModelExportData model)
        {
            writer.Write("\"aero_model\":{\n");
            Property(writer, "model", "FAR FARAeroSection derived directly from exported voxels", true);
            Property(writer, "length_m", model.length, true);
            Property(writer, "section_thickness_m", model.sectionThickness, true);
            Property(writer, "max_cross_section_area_m2", model.maxCrossSectionArea, true);
            Property(writer, "critical_mach", model.criticalMach, true);
            Property(writer, "sonic_drag_area_m2", model.sonicDragArea, true);
            VectorProperty(writer, "main_axis_root", model.mainAxisRoot, true);
            VectorProperty(writer, "canonical_transverse_x_root", model.canonicalTransverseXRoot, true);
            VectorProperty(writer, "canonical_transverse_z_root", model.canonicalTransverseZRoot, true);
            Property(writer, "canonical_frame_from_grid_fin_tags", model.canonicalFrameFromGridFinTags, true);
            Property(writer, "grid_fin_reference_angle_deg", model.gridFinReferenceAngleDeg, true);
            Property(writer, "reference_temperature_k", model.referenceTemperature, true);
            Property(writer, "reference_viscosity_pa_s", model.referenceViscosity, true);
            writer.Write("\"sections\":[\n");
            VoxelAeroSectionExportData[] sections = model.sections ?? Array.Empty<VoxelAeroSectionExportData>();
            for (int i = 0; i < sections.Length; i++)
            {
                if (i > 0)
                    writer.Write(",\n");
                WriteAeroSection(writer, sections[i]);
            }
            writer.Write("\n]}");
        }

        private static void WriteRawAeroSections(
            StreamWriter writer, VoxelAeroSectionExportData[] sections)
        {
            writer.Write("\"raw_aero_sections\":[\n");
            for (int i = 0; i < sections.Length; ++i)
            {
                if (i > 0) writer.Write(",\n");
                WriteAeroSection(writer, sections[i]);
            }
            writer.Write("\n]");
        }

        private static void WriteAeroSection(StreamWriter writer, VoxelAeroSectionExportData section)
        {
            writer.Write('{');
            InlineProperty(writer, "potential_flow_normal_force_m2", section.potentialFlowNormalForce, true);
            InlineProperty(writer, "viscous_crossflow_drag_m2", section.viscousCrossflowDrag, true);
            InlineProperty(writer, "flatness_ratio", section.flatnessRatio, true);
            InlineProperty(writer, "inverse_flatness_ratio", section.inverseFlatnessRatio, true);
            InlineProperty(writer, "hypersonic_moment_forward_m3", section.hypersonicMomentForward, true);
            InlineProperty(writer, "hypersonic_moment_backward_m3", section.hypersonicMomentBackward, true);
            InlineProperty(writer, "diameter_m", section.diameter, true);
            InlineProperty(writer, "merge_factor", section.mergeFactor, true);
            InlineProperty(writer, "stable_id", section.stableId, true);
            InlineProperty(writer, "raw_start_index", section.rawStartIndex, true);
            InlineProperty(writer, "raw_count", section.rawCount, true);
            InlineProperty(writer, "terminal_cap", section.terminalCap, true);
            InlineVectorProperty(writer, "normal_root", section.normalRoot, true);
            InlineCurveProperty(writer, "pressure_forward_curve", section.pressureForwardCurve, true);
            InlineCurveProperty(writer, "pressure_backward_curve", section.pressureBackwardCurve, true);
            InlineCurveProperty(writer, "skin_friction_curve", section.skinFrictionCurve, true);
            writer.Write("\"parts\":[");
            VoxelAeroPartDataExportData[] parts = section.parts ?? Array.Empty<VoxelAeroPartDataExportData>();
            for (int i = 0; i < parts.Length; i++)
            {
                if (i > 0)
                    writer.Write(',');
                VoxelAeroPartDataExportData part = parts[i];
                writer.Write('{');
                InlineProperty(writer, "persistent_id", part.persistentId, true);
                InlineProperty(writer, "component", part.component, true);
                InlineVectorProperty(writer, "application_point_root_m", part.applicationPointRoot, true);
                InlineVectorProperty(writer, "x_reference_root", part.xReferenceRoot, true);
                InlineVectorProperty(writer, "normal_reference_root", part.normalReferenceRoot, true);
                InlineProperty(writer, "drag_factor", part.dragFactor, false);
                writer.Write('}');
            }
            writer.Write("]}");
        }

        private static void Property(StreamWriter writer, string name, string value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            WriteString(writer, value);
            writer.Write(comma ? ",\n" : "\n");
        }

        private static void Property(StreamWriter writer, string name, int value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            writer.Write(value.ToString(Invariant));
            writer.Write(comma ? ",\n" : "\n");
        }

        private static void Property(StreamWriter writer, string name, uint value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            writer.Write(value.ToString(Invariant));
            writer.Write(comma ? ",\n" : "\n");
        }

        private static void Property(StreamWriter writer, string name, double value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            WriteDouble(writer, value);
            writer.Write(comma ? ",\n" : "\n");
        }

        private static void Property(StreamWriter writer, string name, bool value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(value ? ":true" : ":false");
            writer.Write(comma ? ",\n" : "\n");
        }

        private static void VectorProperty(StreamWriter writer, string name, double[] value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            WriteDoubleArray(writer, value);
            writer.Write(comma ? ",\n" : "\n");
        }

        private static void IntArrayProperty(StreamWriter writer, string name, int[] value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            WriteIntArray(writer, value);
            writer.Write(comma ? ",\n" : "\n");
        }

        private static void InlineProperty(StreamWriter writer, string name, string value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            WriteString(writer, value);
            if (comma)
                writer.Write(',');
        }

        private static void InlineProperty(StreamWriter writer, string name, int value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            writer.Write(value.ToString(Invariant));
            if (comma)
                writer.Write(',');
        }

        private static void InlineProperty(StreamWriter writer, string name, uint value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            writer.Write(value.ToString(Invariant));
            if (comma)
                writer.Write(',');
        }

        private static void InlineProperty(StreamWriter writer, string name, double value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            WriteDouble(writer, value);
            if (comma)
                writer.Write(',');
        }

        private static void InlineProperty(StreamWriter writer, string name, bool value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(value ? ":true" : ":false");
            if (comma)
                writer.Write(',');
        }

        private static void InlineVectorProperty(StreamWriter writer, string name, double[] value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            WriteDoubleArray(writer, value);
            if (comma)
                writer.Write(',');
        }

        private static void InlineIntArrayProperty(StreamWriter writer, string name, int[] value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            WriteIntArray(writer, value);
            if (comma)
                writer.Write(',');
        }

        private static void InlineStringArrayProperty(
            StreamWriter writer,
            string name,
            string[] values,
            bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            writer.Write('[');
            string[] items = values ?? Array.Empty<string>();
            for (int i = 0; i < items.Length; i++)
            {
                if (i > 0)
                    writer.Write(',');
                WriteString(writer, items[i]);
            }
            writer.Write(']');
            if (comma)
                writer.Write(',');
        }

        private static void InlineCurveProperty(StreamWriter writer, string name, double[][] value, bool comma)
        {
            WriteString(writer, name);
            writer.Write(':');
            writer.Write('[');
            double[][] curves = value ?? Array.Empty<double[]>();
            for (int i = 0; i < curves.Length; i++)
            {
                if (i > 0)
                    writer.Write(',');
                WriteDoubleArray(writer, curves[i]);
            }
            writer.Write(']');
            if (comma)
                writer.Write(',');
        }

        private static void WriteDoubleArray(StreamWriter writer, double[] values)
        {
            // Non-control-surface parts have no hinge axis. Preserve that
            // optional value as JSON null instead of aborting the export.
            if (values == null)
            {
                writer.Write("null");
                return;
            }

            writer.Write('[');
            for (int i = 0; i < values.Length; i++)
            {
                if (i > 0)
                    writer.Write(',');
                WriteDouble(writer, values[i]);
            }
            writer.Write(']');
        }

        private static void WriteIntArray(StreamWriter writer, int[] values)
        {
            writer.Write('[');
            for (int i = 0; i < values.Length; i++)
            {
                if (i > 0)
                    writer.Write(',');
                writer.Write(values[i].ToString(Invariant));
            }
            writer.Write(']');
        }

        private static void WriteDouble(StreamWriter writer, double value)
        {
            if (double.IsNaN(value) || double.IsInfinity(value))
                throw new InvalidOperationException("Voxel fixed JSON cannot encode a non-finite value.");
            writer.Write(value.ToString("R", Invariant));
        }

        private static void WriteString(StreamWriter writer, string value)
        {
            if (value == null)
            {
                writer.Write("null");
                return;
            }

            writer.Write('"');
            foreach (char character in value)
                switch (character)
                {
                    case '"': writer.Write("\\\""); break;
                    case '\\': writer.Write("\\\\"); break;
                    case '\b': writer.Write("\\b"); break;
                    case '\f': writer.Write("\\f"); break;
                    case '\n': writer.Write("\\n"); break;
                    case '\r': writer.Write("\\r"); break;
                    case '\t': writer.Write("\\t"); break;
                    default:
                        if (character < ' ')
                            writer.Write("\\u" + ((int)character).ToString("x4", Invariant));
                        else
                            writer.Write(character);
                        break;
                }
            writer.Write('"');
        }
    }
}
