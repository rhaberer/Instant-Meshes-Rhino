using InstantMeshes.Core;
using InstantMeshes.RhinoGeometry;

namespace InstantMeshes.GrasshopperHost;

internal sealed record RemeshInput(GeometrySnapshot Geometry, RemeshOptions Options, TimeSpan Conversion);
internal sealed record RemeshOutcome(RemeshInput Input, RemeshResult? Result, Exception? Error);

internal sealed class RemeshBatch : IDisposable
{
    // Serialize solves across components while their memory budget is unqualified.
    private static readonly SemaphoreSlim SolverSlot = new(1);
    private readonly CancellationTokenSource cancellation = new();

    public IReadOnlyDictionary<int, RemeshInput> Inputs { get; }
    public Task<Dictionary<int, RemeshOutcome>> Work { get; }
    public CancellationToken Token => cancellation.Token;

    public RemeshBatch(Dictionary<int, RemeshInput> inputs)
    {
        Inputs = inputs;
        Work = Task.Run(SolveAsync, Token);
    }

    private async Task<Dictionary<int, RemeshOutcome>> SolveAsync()
    {
        var results = new Dictionary<int, RemeshOutcome>(Inputs.Count);
        await SolverSlot.WaitAsync(Token).ConfigureAwait(false);
        try
        {
            foreach (var (index, input) in Inputs)
            {
                Token.ThrowIfCancellationRequested();
                try
                {
                    results.Add(index, new(input, input.Geometry.Solve(input.Options, Token), null));
                }
                catch (Exception ex) when (ex is not OperationCanceledException)
                {
                    results.Add(index, new(input, null, ex));
                }
            }
        }
        finally
        {
            SolverSlot.Release();
        }
        return results;
    }

    public void Cancel() => cancellation.Cancel();

    public void Dispose()
    {
        Cancel();
        // An expired component can release its batch while the worker is still unwinding.
        _ = Work.ContinueWith(completed =>
        {
            completed.Dispose();
            cancellation.Dispose();
        }, CancellationToken.None, TaskContinuationOptions.ExecuteSynchronously, TaskScheduler.Default);
    }
}
