using System.Collections.Generic;

namespace FerramAerospaceResearch.FARPartGeometry
{
    internal sealed class VoxelGridExportData
    {
        public double elementSize;
        public double[] originRoot;
        public double[][] axesRoot;
        public int[] dimensions;
        public int totalVoxelCount;
        public int activeVoxelCount;
        public List<int[]> occupancyRle;
        public List<VoxelCellExportData> activeVoxels;
    }

    internal sealed class VoxelCellExportData
    {
        public int linearIndex;
        public int[] gridIndex;
        public double[] centerRoot;
        public double occupancyFraction;
        public uint partPersistentId;
        public int exposedFaceMask;
        public double[] exposedFaceAreas;
        public double[] surfaceNormalAreaRoot;
    }
}
