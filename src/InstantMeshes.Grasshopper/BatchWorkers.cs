using InstantMeshes.Core;

namespace InstantMeshes.GrasshopperHost;

internal static class BatchWorkers
{
    internal static void Run(int[] limits, CancellationToken token, Action<int, int> solve)
    {
        for (int first = 0; first < limits.Length;)
        {
            token.ThrowIfCancellationRequested();
            int budget = limits[first];
            int end = first + 1;
            // Each consecutive run of equal Grasshopper W values gets its own budget.
            while (end < limits.Length && limits[end] == budget)
            {
                end++;
            }

            int count = end - first;
            int concurrent = Math.Min(count, budget);
            if (concurrent == 1)
            {
                for (int index = first; index < end; index++)
                {
                    token.ThrowIfCancellationRequested();
                    solve(index, budget);
                }
            }
            else
            {
                // More inputs than slots: each active mesh uses one worker. For a short batch,
                // divide the spare slots among its meshes, including the thread doing each solve.
                int perMesh = budget / concurrent, extra = budget % concurrent;
                int start = first;
                SolverParallel.For(count, concurrent, token, offset =>
                    solve(start + offset, perMesh + (offset < extra ? 1 : 0)));
            }
            first = end;
        }
    }
}
