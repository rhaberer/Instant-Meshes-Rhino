using System.Numerics;
using Rhino.Geometry;

namespace InstantMeshes.RhinoGeometry;

public sealed partial class GeometrySnapshot
{
    internal static unsafe GeometrySnapshot? ReadMesh(Mesh mesh, Point3d origin, GeometrySnapshot? previous)
    {
        int vertexCount = mesh.Vertices.Count;
        int faceCount = mesh.Faces.Count;
        bool doublePrecision = mesh.Vertices.UseDoublePrecisionVertices;
        try
        {
            // Native spans stay on the calling thread and never outlive the read-only lock.
            using var buffers = mesh.GetUnsafeLock(false);
            if (buffers is null)
            {
                return null;
            }
            var faceData = buffers.FacesArray(out int count);
            if (faceData == null || count != faceCount)
            {
                return null;
            }
            var faces = new ReadOnlySpan<MeshFace>(faceData, count);
            ReadOnlySpan<Point3d> doubles = default;
            ReadOnlySpan<Point3f> singles = default;
            if (doublePrecision)
            {
                var points = buffers.VertexPoint3dArray(out int length);
                if (points == null || length != vertexCount)
                {
                    return null;
                }
                doubles = new ReadOnlySpan<Point3d>(points, length);
            }
            else
            {
                var points = buffers.VertexPoint3fArray(out int length);
                if (points == null || length != vertexCount)
                {
                    return null;
                }
                singles = new ReadOnlySpan<Point3f>(points, length);
            }

            if (previous?.triangles is not null && previous.Origin == origin &&
                previous.positions.Length == vertexCount && previous.MatchVertices(doubles, singles) &&
                MatchFaces(faces, previous.triangles))
            {
                // Grasshopper reads the current guides independently, including guide removal.
                return previous.guides is null ? previous : new GeometrySnapshot(previous.positions, previous.triangles, origin);
            }

            var positions = new Vector3[vertexCount];
            for (int i = 0; i < vertexCount; i++)
            {
                positions[i] = MeshAdapter.Local(doublePrecision ? doubles[i] : singles[i], origin);
            }
            return new GeometrySnapshot(positions, CopyFaces(faces), origin);
        }
        catch (InvalidOperationException)
        {
            // Rhino can report an unavailable native array. Fall back to the public collections.
            return null;
        }
    }

    private bool MatchVertices(ReadOnlySpan<Point3d> doubles, ReadOnlySpan<Point3f> singles)
    {
        for (int i = 0; i < positions.Length; i++)
        {
            if (MeshAdapter.Local(doubles.IsEmpty ? singles[i] : doubles[i], Origin) != positions[i])
            {
                return false;
            }
        }
        return true;
    }

    private static int[] CopyFaces(ReadOnlySpan<MeshFace> faces)
    {
        // Count the same A-C splits we write, even for faces Rhino flags as invalid.
        int quads = 0;
        foreach (MeshFace face in faces)
        {
            if (face.IsQuad)
            {
                quads++;
            }
        }
        var indices = new int[checked((faces.Length + quads) * 3)];
        int index = 0;
        foreach (MeshFace face in faces)
        {
            indices[index++] = face.A;
            indices[index++] = face.B;
            indices[index++] = face.C;
            if (face.IsQuad)
            {
                indices[index++] = face.A;
                indices[index++] = face.C;
                indices[index++] = face.D;
            }
        }
        return indices;
    }

    private static bool MatchFaces(ReadOnlySpan<MeshFace> faces, ReadOnlySpan<int> indices)
    {
        foreach (MeshFace face in faces)
        {
            if (indices.Length < 3 || indices[0] != face.A || indices[1] != face.B || indices[2] != face.C)
            {
                return false;
            }
            indices = indices[3..];
            if (face.IsQuad)
            {
                if (indices.Length < 3 || indices[0] != face.A || indices[1] != face.C || indices[2] != face.D)
                {
                    return false;
                }
                indices = indices[3..];
            }
        }
        return indices.IsEmpty;
    }
}
