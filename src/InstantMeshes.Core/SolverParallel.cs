using System.Runtime.ExceptionServices;

namespace InstantMeshes.Core;

internal static class SolverParallel
{
    internal const int MinimumRange = 1024;

    internal static void ForRanges(int count, int workers, CancellationToken token, Action<int, int> body)
    {
        if (workers == 1 || count < MinimumRange)
        {
            body(0, count);
            return;
        }

        // Several contiguous ranges per worker amortize scheduling and balance irregular neighborhoods.
        int ranges = Math.Min(workers * 4, 1 + (count - 1) / 256);
        For(ranges, workers, token, range => body(
            (int)((long)count * range / ranges), (int)((long)count * (range + 1) / ranges)));
    }

    internal static void For(int count, int workers, CancellationToken token, Action<int> body)
    {
        var options = new ParallelOptions { CancellationToken = token, MaxDegreeOfParallelism = workers };
        try
        {
            Parallel.For(0, count, options, body);
        }
        catch (AggregateException ex)
        {
            // Callers of the synchronous solver handle its original exception types.
            token.ThrowIfCancellationRequested();
            ExceptionDispatchInfo.Capture(ex.Flatten().InnerExceptions[0]).Throw();
        }
    }
}
