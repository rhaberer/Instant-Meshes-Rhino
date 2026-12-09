using InstantMeshes.Core;
using InstantMeshes.RhinoGeometry;

namespace InstantMeshes.GrasshopperHost;

internal sealed record RemeshInput(GeometrySnapshot Geometry, RemeshOptions Options, TimeSpan Conversion);
internal sealed record RemeshOutcome(RemeshInput Input, RemeshResult? Result, Exception? Error);

internal sealed class RemeshBatch : IDisposable
{
    // One active batch across components keeps overlapping solutions from multiplying their worker budgets.
    private static readonly SemaphoreSlim BatchSlot = new(1);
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
        await BatchSlot.WaitAsync(Token).ConfigureAwait(false);
        try
        {
            var entries = Inputs.ToArray();
            int[] limits = Array.ConvertAll(entries, entry => entry.Value.Options.Workers);
            var outcomes = new RemeshOutcome[entries.Length];
            BatchWorkers.Run(limits, Token, (slot, workers) =>
            {
                RemeshInput input = entries[slot].Value;
                try
                {
                    var options = input.Options with { WorkerLimit = workers };
                    outcomes[slot] = new(input, input.Geometry.Solve(options, Token), null);
                }
                catch (Exception ex) when (ex is not OperationCanceledException)
                {
                    outcomes[slot] = new(input, null, ex);
                }
            });

            Token.ThrowIfCancellationRequested();
            // Publish in Grasshopper iteration order, independent of completion order.
            var results = new Dictionary<int, RemeshOutcome>(entries.Length);
            for (int i = 0; i < entries.Length; i++)
            {
                results.Add(entries[i].Key, outcomes[i]);
            }
            return results;
        }
        finally
        {
            BatchSlot.Release();
        }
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
