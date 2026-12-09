using System.Numerics;
using static InstantMeshes.Core.FieldGeometry;
using static InstantMeshes.Core.Preprocessing;

namespace InstantMeshes.Core;

internal readonly record struct CurveGuide(Vector3[] Points, bool EdgePath);

internal sealed class CurveGuideSet(CurveGuide[] curves, float strength)
{
    public ReadOnlySpan<CurveGuide> Curves => curves;
    public float Strength { get; } = strength;

    public bool Matches(CurveGuideSet other)
    {
        if (Strength != other.Strength || curves.Length != other.Curves.Length)
        {
            return false;
        }

        for (int i = 0; i < curves.Length; i++)
        {
            CurveGuide a = curves[i], b = other.Curves[i];
            if (a.EdgePath != b.EdgePath || !a.Points.AsSpan().SequenceEqual(b.Points))
            {
                return false;
            }
        }
        return true;
    }
}

internal static class CurveGuideConstraints
{
    public static void Add(FieldConstraint[] constraints, PreparedMesh mesh, CurveGuideSet guides,
        int symmetry, float scale, CancellationToken token, int workers = 1)
    {
        var surface = new TriangleProjection(mesh, token, workers);
        double spacing = scale / 8d;
        ReadOnlySpan<CurveGuide> curves = guides.Curves;
        for (int guideIndex = 0; guideIndex < curves.Length; guideIndex++)
        {
            CurveGuide guide = curves[guideIndex];
            Vector3[] points = guide.Points;
            bool applied = false;
            for (int i = 1; i < points.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                Vector3 start = points[i - 1], delta = points[i] - start;
                double length = Math.Sqrt((double)delta.X * delta.X + (double)delta.Y * delta.Y + (double)delta.Z * delta.Z);
                if (!double.IsFinite(length) || length / spacing > int.MaxValue)
                {
                    throw new ArgumentException($"Guide curve {guideIndex + 1} exceeds the sampling range for this edge length.");
                }
                if (length == 0)
                {
                    continue;
                }

                Vector3 tangent = delta / (float)length;
                int samples = (int)Math.Ceiling(length / spacing);
                // Weight by arc length so denser polyline tessellation doesn't make a guide stronger.
                float weight = (float)(length / (spacing * samples));
                for (int j = 0; j < samples; j++)
                {
                    CheckCancellation(j, token);
                    TrianglePoint projection = surface.ClosestPoint(start + delta * (float)((j + 0.5) / samples));
                    if (projection.Triangle < 0)
                    {
                        continue;
                    }
                    for (int corner = 0; corner < 3; corner++)
                    {
                        int vertex = mesh.Triangles[projection.Triangle * 3 + corner];
                        float influence = weight * projection.Barycentric[corner];
                        if (influence > 0)
                        {
                            applied |= Accumulate(ref constraints[vertex], mesh.Normals[vertex], tangent,
                                projection.Point, influence, guide.EdgePath, symmetry);
                        }
                    }
                }
            }

            if (!applied)
            {
                throw new ArgumentException($"Guide curve {guideIndex + 1} must have a usable tangent on the mesh.");
            }
        }

        for (int i = 0; i < constraints.Length; i++)
        {
            CheckCancellation(i, token);
            FieldConstraint constraint = constraints[i];
            // Retain full weights while accumulating, then cap the solve's interpolation weights.
            constraints[i] = constraint with
            {
                OrientationWeight = MathF.Min(constraint.OrientationWeight, 1) * guides.Strength,
                PositionWeight = MathF.Min(constraint.PositionWeight, 1) * guides.Strength
            };
        }
    }

    private static bool Accumulate(ref FieldConstraint constraint, Vector3 normal, Vector3 tangent,
        Vector3 point, float weight, bool edgePath, int symmetry)
    {
        tangent -= normal * Dot(normal, tangent);
        float length = Norm(tangent);
        if (!(length > 1e-6f))
        {
            return false;
        }
        tangent /= length;

        Vector3 direction = tangent;
        float previousWeight = constraint.OrientationWeight;
        if (previousWeight > 0)
        {
            (Vector3 a, Vector3 b) = Orient(constraint.Direction, normal, tangent, normal, symmetry, true);
            direction = Unit(a * previousWeight + b * weight);
        }
        Vector3 origin = constraint.Origin;
        float positionWeight = constraint.PositionWeight;
        Vector3? edgePathTangent = constraint.EdgePathTangent;
        if (edgePath)
        {
            edgePathTangent = edgePathTangent is Vector3 previous
                ? Unit(BlendTangents(previous, positionWeight, tangent, weight))
                : tangent;
            positionWeight += weight;
            origin += (point - origin) * (weight / positionWeight);
        }
        constraint = new(direction, origin, previousWeight + weight, positionWeight, edgePathTangent);
        return true;
    }

    // Reversing a curve preserves its tangent line. Rotating it to another field axis does not.
    internal static Vector3 BlendTangents(Vector3 first, float firstWeight, Vector3 second, float secondWeight) =>
        first * firstWeight + second * MathF.CopySign(secondWeight, Dot(first, second));
}
