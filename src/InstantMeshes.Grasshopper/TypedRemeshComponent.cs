using GH_IO.Serialization;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Parameters;
using Grasshopper.Kernel.Types;
using InstantMeshes.Core;
using InstantMeshes.RhinoGeometry;
using Rhino;
using Rhino.Geometry;

namespace InstantMeshes.GrasshopperHost;

public abstract class TypedRemeshComponentBase : RemeshComponentBase
{
    private const int OrientationGuidesIndex = 15;
    private const int EdgePathGuidesIndex = 16;
    private const int GuideStrengthIndex = 17;

    private protected TypedRemeshComponentBase()
        : base("Instant Meshes (Typed)", "IM Remesh Typed", "Remesh with separate Grasshopper inputs for each solver setting.")
    {
    }

    protected override string HelpDescription => base.HelpDescription + """
        <h3>Density and face type</h3>
        <p>Connect one density target (Edge Length, Target Faces, or Target Vertices) or leave all
        three empty for automatic density. Counts are approximate. Edge Length uses model units.
        Use Position Symmetry 4 for quads and turn on Quad Dominant to allow triangles alongside
        quads. Use Position Symmetry 6 for triangles. For example, connect 1,000 to Target Vertices
        and set Quad Dominant and Align Boundaries to True.</p>
        <p>Align Boundaries and Crease Angle apply to meshes. Smoothing Passes applies to both
        geometry types and also reprojects mesh results onto the input surface. Point Neighbors
        controls the neighborhood size used for point clouds. Worker Limit shares the available
        workers across the batch and within each solve. Results are deterministic at every limit.</p>
        """;

    protected override void RegisterSettings(GH_InputParamManager parameters)
    {
        parameters[parameters.AddNumberParameter("Edge Length", "L", "Target edge length in document units. Leave empty for Auto.",
            GH_ParamAccess.item)].Optional = true;
        parameters[parameters.AddIntegerParameter("Target Faces", "F", "Approximate face count. Leave empty for Auto.",
            GH_ParamAccess.item)].Optional = true;
        parameters[parameters.AddIntegerParameter("Target Vertices", "V", "Approximate vertex count. Leave empty for Auto.",
            GH_ParamAccess.item)].Optional = true;
        parameters.AddIntegerParameter("Orientation Symmetry", "R", "2, 4 or 6. Default 4.",
            GH_ParamAccess.item, 4);
        parameters.AddIntegerParameter("Position Symmetry", "P", "4 for quads or 6 for triangles. Default 4.",
            GH_ParamAccess.item, 4);
        parameters.AddBooleanParameter("Quad Dominant", "Q", "Mix triangles and quads with position symmetry 4. Default false.",
            GH_ParamAccess.item, false);
        parameters.AddBooleanParameter("Intrinsic", "I", "Use intrinsic field alignment. Default false.",
            GH_ParamAccess.item, false);
        parameters.AddBooleanParameter("Align Boundaries", "B", "Align the field to mesh boundaries. Default false.",
            GH_ParamAccess.item, false);
        parameters.AddNumberParameter("Crease Angle", "C", "Dihedral threshold in degrees. Default -1 disables creases.",
            GH_ParamAccess.item, -1);
        parameters.AddIntegerParameter("Smoothing Passes", "S", "Smoothing and reprojection passes. Default 2.",
            GH_ParamAccess.item, 2);
        parameters.AddIntegerParameter("Point Neighbors", "K", "Maximum oriented neighbors per point. Default 10.",
            GH_ParamAccess.item, 10);
        parameters.AddBooleanParameter("Stable Topology", "ST", "Use canonical arithmetic. Default true.",
            GH_ParamAccess.item, true);
        parameters.AddIntegerParameter("Worker Limit", "W", "Maximum workers shared by input items and each solve. Default 4.",
            GH_ParamAccess.item, RemeshOptions.DefaultWorkerLimit);
        parameters.AddBooleanParameter("Deterministic", "DT", "The managed solver uses deterministic execution.",
            GH_ParamAccess.item, true);
    }

    private protected bool HasGuideInputs => Params.Input.Count > OrientationGuidesIndex;

    private protected static IGH_Param[] CreateGuideInputs()
    {
        var strength = new Param_Number
        {
            Name = "Guide Strength",
            NickName = "GS",
            Description = "Influence of the guide curves from 0 (off) to 1 (full). Default 1.",
            Access = GH_ParamAccess.item,
            Optional = true
        };
        strength.SetPersistentData(new GH_Number(1));
        return
        [
            new Param_Curve
            {
                Name = "Orientation Guides", NickName = "OG", Description = "Curves that steer mesh edge directions.",
                Access = GH_ParamAccess.list, Optional = true
            },
            new Param_Curve
            {
                Name = "Edge Path Guides", NickName = "EP",
                Description = "Curves that steer edge directions and attract a row of edges.",
                Access = GH_ParamAccess.list, Optional = true
            },
            strength
        ];
    }

    internal void EnsureGuideInputs()
    {
        if (HasGuideInputs)
        {
            return;
        }

        foreach (IGH_Param parameter in CreateGuideInputs())
        {
            Params.RegisterInputParam(parameter);
        }
        Params.OnParametersChanged();
    }

    private protected override GeometrySnapshot ReadGuides(IGH_DataAccess data, GeometrySnapshot snapshot)
    {
        if (!HasGuideInputs)
        {
            return snapshot;
        }

        List<Curve> orientation = [], edgePaths = [];
        data.GetDataList(OrientationGuidesIndex, orientation);
        data.GetDataList(EdgePathGuidesIndex, edgePaths);
        if (orientation.Count == 0 && edgePaths.Count == 0)
        {
            return snapshot;
        }

        double strength = 1;
        data.GetData(GuideStrengthIndex, ref strength);
        if (!double.IsFinite(strength) || strength < 0 || strength > 1)
        {
            throw new ArgumentOutOfRangeException(nameof(strength), "Guide strength must be between 0 and 1.");
        }
        if (strength == 0)
        {
            return snapshot;
        }

        RhinoDoc? document = RhinoDoc.ActiveDoc;
        return snapshot.WithGuides(orientation, edgePaths, (float)strength,
            document?.ModelAbsoluteTolerance ?? 0.001, document?.ModelAngleToleranceRadians ?? Math.PI / 180);
    }

    protected override RemeshOptions ReadOptions(IGH_DataAccess data)
    {
        double scale = 0, crease = -1;
        int faceCount = 0, vertices = 0;
        int orientation = 4, position = 4, passes = 2, neighbors = 10, workers = RemeshOptions.DefaultWorkerLimit;
        bool dominant = false, intrinsic = false, boundary = false;
        bool stable = true, deterministic = true;
        bool hasScale = data.GetData(1, ref scale);
        bool hasFaces = data.GetData(2, ref faceCount);
        bool hasVertices = data.GetData(3, ref vertices);
        if ((hasScale && (hasFaces || hasVertices)) || (hasFaces && hasVertices))
        {
            throw new ArgumentException("Connect at most one density target.");
        }

        data.GetData(4, ref orientation);
        data.GetData(5, ref position);
        data.GetData(6, ref dominant);
        data.GetData(7, ref intrinsic);
        data.GetData(8, ref boundary);
        data.GetData(9, ref crease);
        data.GetData(10, ref passes);
        data.GetData(11, ref neighbors);
        data.GetData(12, ref stable);
        data.GetData(13, ref workers);
        data.GetData(14, ref deterministic);
        if (workers < 1)
        {
            throw new ArgumentOutOfRangeException(nameof(workers), "Worker limit must be positive.");
        }

        if (!deterministic)
        {
            AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, "The managed solver always uses deterministic execution.");
        }

        FaceMode faceMode = position switch
        {
            4 => dominant ? FaceMode.QuadDominant : FaceMode.PureQuads,
            3 or 6 => FaceMode.Triangles,
            _ => throw new ArgumentException("Position symmetry must be 4 or 6.")
        };
        return new RemeshOptions
        {
            Density = hasScale ? DensityMode.EdgeLength
                : hasFaces ? DensityMode.Faces
                : hasVertices ? DensityMode.Vertices
                : DensityMode.Auto,
            Target = hasScale ? scale : hasFaces ? faceCount : vertices,
            Faces = faceMode,
            OrientationSymmetry = orientation,
            Extrinsic = !intrinsic,
            AlignToBoundaries = boundary,
            CreaseAngle = crease == -1 ? null : (float)crease,
            SmoothingPasses = passes,
            PointNeighbors = neighbors,
            WorkerLimit = workers,
            StableTopology = stable
        };
    }
}

public sealed class TypedRemeshComponent : TypedRemeshComponentBase
{
    internal static readonly Guid Id = new("ea19df94-7407-4318-8a46-86ce7266600d");

    public override Guid ComponentGuid => Id;

    protected override string HelpDescription => base.HelpDescription + """
        <h3>Guide curves</h3>
        <p>Connect contours or other curves on or near the input mesh. Orientation Guides steer
        edge direction. Edge Path Guides also pull a row of edges toward the curve. You can use
        both inputs in one solve. Guide Strength ranges from 0 to 1 and defaults to 1. The result
        follows guides approximately, depending on edge length and nearby constraints.</p>
        """ + HelpSources;

    protected override void RegisterSettings(GH_InputParamManager parameters)
    {
        base.RegisterSettings(parameters);
        foreach (IGH_Param parameter in CreateGuideInputs())
        {
            parameters.AddParameter(parameter);
        }
    }
}

[Obsolete("Use the current Instant Meshes (Typed) component.")]
public sealed class LegacyTypedRemeshComponent : TypedRemeshComponentBase
{
    private const string GuideInputsSaved = "GuideInputs";

    public override Guid ComponentGuid => TypedRemeshUpgrade.LegacyId;
    public override GH_Exposure Exposure => GH_Exposure.hidden;

    protected override string HelpDescription => base.HelpDescription + """
        <p>To replace this archived component, choose Solution → Upgrade Components in Grasshopper.</p>
        """ + HelpSources;

    public override bool Read(GH_IReader reader)
    {
        // Pre-release guide builds used this ID and marked archives containing the extra inputs.
        if (reader.ItemExists(GuideInputsSaved))
        {
            EnsureGuideInputs();
        }
        return base.Read(reader);
    }

    public override bool Write(GH_IWriter writer)
    {
        if (HasGuideInputs)
        {
            writer.SetBoolean(GuideInputsSaved, true);
        }
        return base.Write(writer);
    }
}

public sealed class TypedRemeshUpgrade : IGH_UpgradeObject
{
    internal static readonly Guid LegacyId = new("b96819cc-ca44-4cf2-b043-30d8b232f247");

    public DateTime Version => new(2026, 12, 9);
    public Guid UpgradeFrom => LegacyId;
    public Guid UpgradeTo => TypedRemeshComponent.Id;

    public IGH_DocumentObject? Upgrade(IGH_DocumentObject target, GH_Document document)
    {
        if (target is not IGH_Component old || old.ComponentGuid != LegacyId)
        {
            return null;
        }

        var replacement = new TypedRemeshComponent();
        if (!GH_UpgradeUtil.SwapComponents(old, replacement))
        {
            return null;
        }

        // The swap moves the original ports and their data. Append any ports the archive lacked.
        replacement.EnsureGuideInputs();
        return replacement;
    }
}
