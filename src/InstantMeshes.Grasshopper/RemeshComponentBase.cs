using System.Diagnostics;
using System.Diagnostics.CodeAnalysis;
using System.Drawing;
using Grasshopper;
using Grasshopper.GUI.Widgets;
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
    // All component state is owned by the solution thread. A worker receives its own input collection.
    private Dictionary<int, RemeshOutcome> previousResults = [];
    private Dictionary<int, RemeshOutcome> currentResults = [];
    private Dictionary<int, RemeshOutcome> finished = [];
    private Dictionary<int, RemeshInput> queued = [];
    private GH_Document? interactiveDocument;
    private GH_Document? deferredDocument;
    private RemeshBatch? active;
    private bool publishing;
    private readonly Stopwatch computationClock = new();
    private TimeSpan finishedBatchTime;
    private TimeSpan publishedBatchTime;
    private int cacheHits;

    public override TimeSpan ProcessorTime => publishedBatchTime + computationClock.Elapsed;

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
        <p>On the Grasshopper canvas, you can continue editing while the component displays
        <em>Remeshing…</em>. Changing an input replaces the pending solve. Press Escape to cancel.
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
    private protected virtual GeometrySnapshot ReadGuides(IGH_DataAccess data, GeometrySnapshot snapshot) => snapshot;

    protected override void RegisterOutputParams(GH_OutputParamManager parameters)
    {
        parameters.AddMeshParameter("Mesh", "M", "Remeshed geometry", GH_ParamAccess.item);
        parameters.AddIntegerParameter("Vertices", "V", "Actual vertex count", GH_ParamAccess.item);
        parameters.AddIntegerParameter("Faces", "F", "Actual face count", GH_ParamAccess.item);
        parameters.AddTextParameter("Status", "S",
            "Remeshing… while work is pending, then the resolved edge length and timings or a diagnostic.",
            GH_ParamAccess.item);
    }

    private GH_Document? InteractiveDocument()
    {
        GH_Document? document = OnPingDocument();
        return !RhinoApp.IsRunningHeadless && !RhinoApp.InvokeRequired &&
            document is not null && document == Instances.ActiveCanvas?.Document && document.RunningAsCommand() is null
            ? document : null;
    }

    protected override void ExpireDownStreamObjects()
    {
        if (Locked || finished.Count > 0 || InteractiveDocument() is not { } document)
        {
            ClearDeferral();
            base.ExpireDownStreamObjects();
            return;
        }

        // Keep recipients' last results until the replacement batch is ready.
        // A missing input can skip SolveInstance entirely, so check for that at solution end.
        if (deferredDocument != document)
        {
            ClearDeferral();
            deferredDocument = document;
            document.SolutionEnd += OnSolutionEnd;
        }
    }

    private void OnSolutionEnd(object? sender, GH_SolutionEventArgs e)
    {
        ClearDeferral();
        if (active is not null || !Params.Output.Any(output => output.Recipients.Count > 0))
        {
            return;
        }

        // Cache hits, invalid inputs and disconnects have no worker to trigger publication.
        // Expire only recipients, since our output parameters already contain the new data.
        foreach (var output in Params.Output)
        {
            foreach (var recipient in output.Recipients)
            {
                recipient.ExpireSolution(false);
            }
        }
        e.Document.ScheduleSolution(1);
    }

    private void ClearDeferral()
    {
        if (deferredDocument is not null)
        {
            deferredDocument.SolutionEnd -= OnSolutionEnd;
            deferredDocument = null;
        }
    }

    protected override void BeforeSolveInstance()
    {
        computationClock.Restart();
        publishedBatchTime = TimeSpan.Zero;
        cacheHits = 0;
        publishing = finished.Count > 0;
        (previousResults, currentResults) = (currentResults, previousResults);
        currentResults.Clear();
        interactiveDocument = InteractiveDocument();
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
            int index = data.Iteration;
            GeometrySnapshot snapshot = geometry.ScriptVariable() switch
            {
                Mesh mesh => SnapshotMesh(mesh, index),
                PointCloud cloud => MeshAdapter.Snapshot(cloud),
                _ => throw new ArgumentException("Connect a mesh or an oriented point cloud.")
            };
            RemeshOptions options = ReadOptions(data);
            snapshot = ReadGuides(data, snapshot);
            var input = new RemeshInput(snapshot, options, timer.Elapsed);
            bool cached = false;
            RemeshOutcome outcome;
            if (TakeMatching(finished, index, input, out var completed))
            {
                // Count the background pass once, even when several iterations ran in parallel.
                // A slider can preempt publication, so only carry time over for matching results.
                publishedBatchTime = finishedBatchTime;
                outcome = completed;
            }
            else if (TakeMatching(previousResults, index, input, out var previous) && (previous.Error is null || publishing))
            {
                outcome = previous;
                cached = true;
            }
            else if (interactiveDocument is not null)
            {
                queued.Add(index, input);
                data.SetData(3, "Remeshing…");
                return;
            }
            else
            {
                // Scripted, Player and nested documents consume the result in this solution.
                outcome = SolveSynchronously(input);
            }

            if (outcome.Error is { } error)
            {
                // Keep sibling diagnostics during a follow-up solution. A user recompute retries failures.
                currentResults[index] = outcome;
                AddRuntimeMessage(error is OperationCanceledException ? GH_RuntimeMessageLevel.Warning : GH_RuntimeMessageLevel.Error,
                    error.Message);
                data.SetData(3, error.Message);
                return;
            }

            RemeshResult result = outcome.Result!;
            var outputTimer = Stopwatch.StartNew();
            Mesh output = MeshAdapter.ToMesh(result, snapshot.Origin);
            TimeSpan outputTime = outputTimer.Elapsed;
            TimeSpan solveTime = cached ? TimeSpan.Zero : result.Diagnostics.Elapsed;
            TimeSpan inputTime = cached ? input.Conversion : outcome.Input.Conversion;
            currentResults[index] = outcome;
            data.SetData(0, output);
            data.SetData(1, result.VertexCount);
            data.SetData(2, result.FaceCount);
            if (cached)
            {
                cacheHits++;
            }
            data.SetData(3, FormattableString.Invariant(
                $"Complete · edge length {result.Diagnostics.EdgeLength:G6} · input {inputTime.TotalMilliseconds:F1} ms · solve {solveTime.TotalMilliseconds:F1} ms · output {outputTime.TotalMilliseconds:F1} ms · total {(inputTime + solveTime + outputTime).TotalMilliseconds:F1} ms"));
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

    private GeometrySnapshot SnapshotMesh(Mesh mesh, int index)
    {
        var saved = finished.GetValueOrDefault(index) ?? previousResults.GetValueOrDefault(index);
        return MeshAdapter.Snapshot(mesh, saved?.Input.Geometry);
    }

    private static bool TakeMatching(Dictionary<int, RemeshOutcome> results, int index, RemeshInput input,
        [NotNullWhen(true)] out RemeshOutcome? outcome) =>
        results.Remove(index, out outcome) && outcome.Input.Options == input.Options &&
        outcome.Input.Geometry.HasSameGeometry(input.Geometry);

    protected override void AfterSolveInstance()
    {
        previousResults.Clear();
        finished.Clear();
        if (queued.Count == 0 || interactiveDocument is null || interactiveDocument.AbortRequested)
        {
            computationClock.Stop();
            queued.Clear();
            Message = TimingMessage();
            return;
        }

        var batch = new RemeshBatch(queued);
        active = batch;
        queued = [];
        Message = "Remeshing…";
        RhinoApp.EscapeKeyPressed += OnEscape;
        RhinoApp.Idle += OnIdle;
        _ = batch.Work.ContinueWith(_ =>
        {
            if (!RhinoApp.IsClosing)
            {
                RhinoApp.InvokeOnUiThread((Action)(() => TryPublish(batch)));
            }
        }, TaskScheduler.Default);
    }

    private string TimingMessage()
    {
        if (interactiveDocument is null || RunCount < 1 || currentResults.Count != RunCount ||
            currentResults.Values.Any(outcome => outcome.Error is not null))
        {
            return string.Empty;
        }

        // A recompute can reuse the mesh in less than the profiler's display threshold.
        // Keep the original solve identifiable without charging its cost to this solution.
        if (cacheHits == RunCount && RunCount == 1)
        {
            var elapsed = currentResults.Values.First().Result!.Diagnostics.Elapsed;
            return $"Cached · last solve {elapsed.TotalMilliseconds:0.#} ms";
        }

        bool cached = cacheHits == RunCount;
        double ms = ProcessorTime.TotalMilliseconds;
        if (GH_ProfilerWidget.SharedVisible && GH_ProfilerWidget.ShowDuration && ms <= GH_ProfilerWidget.Threshold)
        {
            return cached ? $"Cached · {ms:0.0} ms" : $"{ms:0.0} ms";
        }
        return cached ? "Cached" : string.Empty;
    }

    private void OnEscape(object? sender, EventArgs e) => active?.Cancel();

    // A worker may finish while Grasshopper is still solving. Retry at idle in that case.
    private void OnIdle(object? sender, EventArgs e) => TryPublish(active);

    private void TryPublish(RemeshBatch? batch)
    {
        // A queued notification may arrive after an input edit or after idle already published.
        if (batch is null || batch != active)
        {
            return;
        }
        var document = interactiveDocument;
        if (document is null || OnPingDocument() != document || RhinoApp.IsClosing || Locked)
        {
            StopWorker();
            return;
        }
        if (!batch.Work.IsCompleted || document.SolutionDepth != 0)
        {
            return;
        }

        try
        {
            batch.Token.ThrowIfCancellationRequested();
            finished = batch.Work.GetAwaiter().GetResult();
        }
        catch (Exception ex)
        {
            Exception error = ex is OperationCanceledException ? new OperationCanceledException("Remeshing cancelled.") : ex;
            finished = batch.Inputs.ToDictionary(pair => pair.Key, pair => new RemeshOutcome(pair.Value, null, error));
        }
        StopWorker();
        finishedBatchTime = ProcessorTime;

        // Expire before scheduling. If a slider preempts the schedule, its solution also collects the results.
        ExpireSolution(false);
        // Grasshopper calls ClearData during expiration. Keep the completed time visible
        // until BeforeSolveInstance starts validating the results for publication.
        publishedBatchTime = finishedBatchTime;
        document.ScheduleSolution(1);
    }

    public override void ClearData()
    {
        // This also runs when a required input is disconnected and SolveInstance will be skipped.
        StopWorker();
        Message = string.Empty;
        computationClock.Reset();
        publishedBatchTime = TimeSpan.Zero;
        base.ClearData();
    }

    private void StopWorker()
    {
        if (active is null)
        {
            return;
        }
        RhinoApp.Idle -= OnIdle;
        RhinoApp.EscapeKeyPressed -= OnEscape;
        computationClock.Stop();
        active.Dispose();
        active = null;
        Message = string.Empty;
    }

    private void ResetWork()
    {
        ClearDeferral();
        StopWorker();
        previousResults.Clear();
        currentResults.Clear();
        finished.Clear();
        queued.Clear();
        interactiveDocument = null;
    }

    public override void RemovedFromDocument(GH_Document document)
    {
        ResetWork();
        base.RemovedFromDocument(document);
    }

    public override void DocumentContextChanged(GH_Document document, GH_DocumentContext context)
    {
        if (context == GH_DocumentContext.Unloaded && active is not null)
        {
            // Returning to this canvas must solve the inputs whose worker is being cancelled.
            ExpireSolution(false);
        }
        if (context is GH_DocumentContext.Close or GH_DocumentContext.Unloaded)
        {
            ResetWork();
        }
        base.DocumentContextChanged(document, context);
    }

    private RemeshOutcome SolveSynchronously(RemeshInput input)
    {
        GH_Document? document = OnPingDocument();
        bool interactive = !RhinoApp.IsRunningHeadless && !RhinoApp.InvokeRequired && Instances.ActiveCanvas is not null;
        using var batch = new RemeshBatch(new() { [0] = input });
        WaitHandle finished = ((IAsyncResult)batch.Work).AsyncWaitHandle;
        try
        {
            while (!finished.WaitOne(100))
            {
                if (interactive && Message != "Remeshing…")
                {
                    Message = "Remeshing…";
                    OnDisplayExpired(true);
                }
                if (document?.AbortRequested == true || RhinoApp.IsClosing ||
                    document?.Context is GH_DocumentContext.Close or GH_DocumentContext.Unloaded ||
                    OnPingDocument() != document || (interactive && GH_Document.IsEscapeKeyDown()))
                {
                    document?.RequestAbortSolution();
                    throw new OperationCanceledException();
                }
            }
        }
        finally
        {
            if (!batch.Work.IsCompleted)
            {
                batch.Cancel();
                finished.WaitOne();
            }
        }
        return batch.Work.GetAwaiter().GetResult()[0];
    }
}
