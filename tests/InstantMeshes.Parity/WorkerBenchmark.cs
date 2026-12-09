using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Text.Json;
using InstantMeshes.Core;
using InstantMeshes.GrasshopperHost;

internal static class WorkerBenchmark
{
    internal static void Run(string path, int target, string arithmetic, string scenario)
    {
        if (arithmetic is not ("ordinary" or "stable") ||
            scenario is not ("quads" or "triangles" or "crease" or "boundaries" or "guides" or "points" or "batch"))
        {
            throw new ArgumentException("Expected stable or ordinary, and quads, triangles, crease, boundaries, guides, points or batch.");
        }
        var (vertices, faces, normals) = ResultParity.ReadObj(path);
        var options = new RemeshOptions
        {
            Density = DensityMode.Vertices,
            Target = target,
            StableTopology = arithmetic == "stable",
            Faces = scenario switch
            {
                "triangles" => FaceMode.Triangles,
                "points" or "boundaries" or "crease" => FaceMode.QuadDominant,
                _ => FaceMode.PureQuads
            },
            CreaseAngle = scenario == "crease" ? 35 : null,
            AlignToBoundaries = scenario == "boundaries",
            Extrinsic = scenario != "triangles",
            OrientationSymmetry = scenario == "triangles" ? 6 : 4
        };
        CurveGuideSet? guides = scenario == "guides" ? new([
            new([vertices[0], vertices[vertices.Length / 8], vertices[vertices.Length / 4]], false),
            new([vertices[vertices.Length / 3], vertices[vertices.Length / 2]], true)
        ], 0.65f) : null;

        string[]? reference = null;
        var samples = new List<object>();
        for (int round = -2; round < 4; round++)
        {
            int[] order = round % 2 == 0 ? [1, 4] : [4, 1];
            foreach (int limit in order)
            {
                var results = new RemeshResult[scenario == "batch" ? 8 : 1];
                var requested = options with { WorkerLimit = limit };
                int[] limits = Enumerable.Repeat(requested.Workers, results.Length).ToArray();
                var watch = Stopwatch.StartNew();
                if (scenario == "batch")
                {
                    BatchWorkers.Run(limits, default, Solve);
                }
                else
                {
                    Solve(0, limit);
                }
                watch.Stop();
                string[] hashes = Array.ConvertAll(results, GeometryHash);
                reference ??= hashes;
                if (!reference.SequenceEqual(hashes))
                {
                    throw new InvalidDataException($"Geometry differed at worker limit {limit}, round {round}.");
                }
                if (round >= 0)
                {
                    samples.Add(new { round, workers = limit, milliseconds = watch.Elapsed.TotalMilliseconds });
                }

                void Solve(int slot, int workers)
                {
                    var item = options with { WorkerLimit = workers, Target = target + 10 * slot };
                    results[slot] = scenario == "points" ? Remesher.RemeshPoints(vertices, normals, item) :
                        Remesher.RemeshTriangles(vertices, faces, guides, item, default);
                }
            }
        }
        Console.WriteLine(JsonSerializer.Serialize(new
        {
            input = Path.GetFileName(path),
            vertices = vertices.Length,
            triangles = faces.Length / 3,
            target,
            arithmetic,
            scenario,
            hashes = reference,
            samples
        }));
    }

    private static string GeometryHash(RemeshResult result)
    {
        using var hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
        hash.AppendData(BitConverter.GetBytes(result.FaceArity));
        hash.AppendData(MemoryMarshal.AsBytes(result.Positions.AsSpan()));
        hash.AppendData(MemoryMarshal.AsBytes(result.VertexNormals.AsSpan()));
        hash.AppendData(MemoryMarshal.AsBytes(result.Indices.AsSpan()));
        hash.AppendData(MemoryMarshal.AsBytes(result.FaceNormals.AsSpan()));
        return Convert.ToHexString(hash.GetHashAndReset());
    }
}
