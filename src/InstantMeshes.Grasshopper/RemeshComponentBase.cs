using System.Diagnostics;
using System.Drawing;
using Grasshopper;
using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using InstantMeshes.Core;
using InstantMeshes.RhinoGeometry;
using Rhino;
using Rhino.Geometry;

namespace InstantMeshes.GrasshopperHost;

public sealed class InstantMeshesAssembly : GH_AssemblyInfo
{
    public override string Name => "Instant Meshes";
    public override string Description => "Field-aligned remeshing with Instant Meshes, by Jakob, Tarini, Panozzo and Sorkine-Hornung.";
    public override string AuthorName => "Ronny Haberer";
    public override Guid Id => new("f06145fb-0e43-4529-8de6-fde87fca50b8");
}

public abstract class RemeshComponentBase : GH_Component
{
    // Serialize solves across components while their memory budget is unqualified.
    private static readonly SemaphoreSlim SolverSlot = new(1);

    private sealed record CachedResult(GeometrySnapshot Geometry, RemeshOptions Options, RemeshResult Result);
    private Dictionary<int, CachedResult> previousResults = [];
    private Dictionary<int, CachedResult> currentResults = [];

    protected RemeshComponentBase(string name, string nickname, string description)
        : base(name, nickname, description, "Mesh", "IM")
    {
    }

    protected override Bitmap Icon
    {
        get
        {
            using Stream stream = typeof(RemeshComponentBase).Assembly.GetManifestResourceStream(
                "InstantMeshes.Grasshopper.ComponentIcon.png")!;
            using var bitmap = new Bitmap(stream);
            return new Bitmap(bitmap);
        }
    }

    protected override string HelpDescription => """
        <p>Connect a Rhino mesh with faces or a Rhino point cloud with at least three points and a
        consistently oriented normal per point. Mesh quads are triangulated before solving.
        The output mesh has recomputed normals. UVs, vertex colors, and custom attributes are omitted.</p>
        <p>Grasshopper waits for the finished mesh before running downstream components.
        During a long solve you can pan or zoom the canvas, or press Escape to cancel.
        Editing resumes when remeshing finishes.
        Mesh, Vertices, Faces, and Status update together on success.
        Check the component's runtime messages for warnings or errors.</p>
        """;

    protected const string HelpSources = """
        <h3>Sources</h3>
        <ul>
          <li><a href="https://github.com/rhaberer/Instant-Meshes-Rhino">Rhino and Grasshopper project</a></li>
          <li><a href="https://igl.ethz.ch/projects/instant-meshes/">Instant Field-Aligned Meshes paper</a></li>
          <li><a href="https://github.com/wjakob/instant-meshes">Original Instant Meshes source</a></li>
        </ul>
        """;

    protected sealed override void RegisterInputParams(GH_InputParamManager parameters)
    {
        parameters.AddGenericParameter("Geometry", "G",
            "Rhino mesh with faces, or a Rhino point cloud with at least three points and an oriented normal per point.",
            GH_ParamAccess.item);
        RegisterSettings(parameters);
    }

    protected abstract void RegisterSettings(GH_InputParamManager parameters);
    protected abstract RemeshOptions ReadOptions(IGH_DataAccess data);

    protected override void RegisterOutputParams(GH_OutputParamManager parameters)
    {
        parameters.AddMeshParameter("Mesh", "M", "Remeshed geometry", GH_ParamAccess.item);
        parameters.AddIntegerParameter("Vertices", "V", "Actual vertex count", GH_ParamAccess.item);
        parameters.AddIntegerParameter("Faces", "F", "Actual face count", GH_ParamAccess.item);
        parameters.AddTextParameter("Status", "S",
            "Resolved edge length and timings for the finished mesh, or a diagnostic if remeshing failed.",
            GH_ParamAccess.item);
    }

    protected override void BeforeSolveInstance()
    {
        (previousResults, currentResults) = (currentResults, previousResults);
        currentResults.Clear();
    }

    protected override void SolveInstance(IGH_DataAccess data)
    {
        IGH_Goo? geometry = null;
        if (!data.GetData(0, ref geometry) || geometry is null)
        {
            return;
        }

        try
        {
            var timer = Stopwatch.StartNew();
            GeometrySnapshot snapshot = geometry.ScriptVariable() switch
            {
                Mesh mesh => MeshAdapter.Snapshot(mesh),
                PointCloud cloud => MeshAdapter.Snapshot(cloud),
                _ => throw new ArgumentException("Connect a mesh or an oriented point cloud.")
            };
            RemeshOptions options = ReadOptions(data);
            TimeSpan inputTime = timer.Elapsed;
            bool cached = previousResults.Remove(data.Iteration, out CachedResult? previous) &&
                previous.Options == options && previous.Geometry.HasSameGeometry(snapshot);
            RemeshResult result = cached ? previous!.Result : Solve(snapshot, options);
            TimeSpan outputStart = timer.Elapsed;
            Mesh output = MeshAdapter.ToMesh(result, snapshot.Origin);
            TimeSpan total = timer.Elapsed;

            currentResults[data.Iteration] = new(snapshot, options, result);
            data.SetData(0, output);
            data.SetData(1, result.VertexCount);
            data.SetData(2, result.FaceCount);
            double solveMilliseconds = cached ? 0 : result.Diagnostics.Elapsed.TotalMilliseconds;
            data.SetData(3, FormattableString.Invariant(
                $"Complete · edge length {result.Diagnostics.EdgeLength:G6} · input {inputTime.TotalMilliseconds:F1} ms · solve {solveMilliseconds:F1} ms · output {(total - outputStart).TotalMilliseconds:F1} ms · total {total.TotalMilliseconds:F1} ms"));
        }
        catch (OperationCanceledException)
        {
            const string message = "Remeshing cancelled.";
            AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, message);
            data.SetData(3, message);
            data.AbortComponentSolution();
        }
        catch (Exception ex)
        {
            AddRuntimeMessage(GH_RuntimeMessageLevel.Error, ex.Message);
            data.SetData(3, ex.Message);
        }
    }

    public override void RemovedFromDocument(GH_Document document)
    {
        previousResults.Clear();
        currentResults.Clear();
        base.RemovedFromDocument(document);
    }

    private RemeshResult Solve(GeometrySnapshot snapshot, RemeshOptions options)
    {
        GH_Document? document = OnPingDocument();
        var canvas = RhinoApp.IsRunningHeadless || RhinoApp.InvokeRequired ? null : Instances.ActiveCanvas;
        using var cancellation = new CancellationTokenSource();
        CancellationToken token = cancellation.Token;
        using var worker = Task.Run(() =>
        {
            SolverSlot.Wait(token);
            try
            {
                return snapshot.Solve(options, token);
            }
            finally
            {
                SolverSlot.Release();
            }
        });

        WaitHandle finished = ((IAsyncResult)worker).AsyncWaitHandle;
        int waitMilliseconds = canvas is null ? 100 : 15;
        if (finished.WaitOne(waitMilliseconds))
        {
            return worker.GetAwaiter().GetResult();
        }

        // Keep the solution on the stack for downstream consumers. Grasshopper's
        // navigation-only canvas mode allows pan and zoom while the UI processes events.
        bool restoreModifiers = canvas?.ModifiersEnabled == true;
        try
        {
            if (restoreModifiers)
            {
                canvas!.ModifiersEnabled = false;
            }
            if (canvas is not null)
            {
                Message = "Remeshing…";
                OnDisplayExpired(true);
            }
            do
            {
                if (canvas is not null && !RhinoApp.IsClosing)
                {
                    RhinoApp.Wait();
                }
                if (!token.IsCancellationRequested && (document?.AbortRequested == true || RhinoApp.IsClosing ||
                    document?.Context is GH_DocumentContext.Close or GH_DocumentContext.Unloaded ||
                    OnPingDocument() != document || (canvas is not null && GH_Document.IsEscapeKeyDown())))
                {
                    cancellation.Cancel();
                    document?.RequestAbortSolution();
                }
            }
            while (!finished.WaitOne(waitMilliseconds));
            token.ThrowIfCancellationRequested();
            return worker.GetAwaiter().GetResult();
        }
        finally
        {
            if (!worker.IsCompleted)
            {
                cancellation.Cancel();
                finished.WaitOne();
            }
            if (restoreModifiers && !RhinoApp.IsClosing)
            {
                canvas!.ModifiersEnabled = true;
            }
        }
    }

    protected override void AfterSolveInstance()
    {
        previousResults.Clear();
        Message = string.Empty;
    }
}
