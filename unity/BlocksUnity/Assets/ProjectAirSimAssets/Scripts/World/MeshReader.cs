// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

namespace UnityProjectAirSim.World
{
    /// <summary>
    /// Reads the points and triangles of a mesh. Unity only hands them out if the
    /// mesh was imported with Read/Write. The others are in the graphics memory.
    /// </summary>
    public static class MeshReader
    {
        /// <summary>Returns false if the mesh cannot be read.</summary>
        public static bool Read(Mesh mesh, out Vector3[] points, out int[] triangles)
        {
            if (mesh.isReadable)
            {
                points = mesh.vertices;
                triangles = mesh.triangles;
                return true;
            }

            points = null;
            triangles = null;
            // Without graphics there are buffers too, but only zeros in them
            if (SystemInfo.graphicsDeviceType == GraphicsDeviceType.Null) return false;
            try
            {
                points = ReadPoints(mesh);
                triangles = ReadTriangles(mesh);
            }
            catch (Exception e)  // depends on the graphics device
            {
                Debug.LogException(e);
            }
            return points != null && triangles != null;
        }

        private static Vector3[] ReadPoints(Mesh mesh)
        {
            const VertexAttribute position = VertexAttribute.Position;
            var format = mesh.GetVertexAttributeFormat(position);
            var isHalf = format == VertexAttributeFormat.Float16;
            if ((!isHalf && format != VertexAttributeFormat.Float32) ||
                mesh.GetVertexAttributeDimension(position) < 3)
            {
                return null;
            }

            using var buffer = mesh.GetVertexBuffer(mesh.GetVertexAttributeStream(position));
            var bytes = ReadBytes(buffer);
            if (bytes == null) return null;

            var points = new Vector3[mesh.vertexCount];
            var offset = mesh.GetVertexAttributeOffset(position);
            for (int i = 0; i < points.Length; ++i)
            {
                for (int axis = 0; axis < 3; ++axis)
                {
                    var place = i * buffer.stride + offset + axis * (isHalf ? 2 : 4);
                    points[i][axis] =
                        isHalf ? Mathf.HalfToFloat(BitConverter.ToUInt16(bytes, place))
                               : BitConverter.ToSingle(bytes, place);
                }
            }
            return IsPlausible(points, mesh.bounds) ? points : null;
        }

        private static int[] ReadTriangles(Mesh mesh)
        {
            using var buffer = mesh.GetIndexBuffer();
            var bytes = ReadBytes(buffer);
            if (bytes == null) return null;

            var triangles = new List<int>();
            for (int part = 0; part < mesh.subMeshCount; ++part)
            {
                var topology = mesh.GetTopology(part);
                var isQuads = topology == MeshTopology.Quads;
                if (!isQuads && topology != MeshTopology.Triangles) continue;

                var corners = isQuads ? new[] { 0, 1, 2, 0, 2, 3 } : new[] { 0, 1, 2 };
                var step = isQuads ? 4 : 3;
                var first = (int)mesh.GetIndexStart(part);
                var end = first + (int)mesh.GetIndexCount(part);
                var basePoint = (int)mesh.GetBaseVertex(part);
                for (; first + step <= end; first += step)
                {
                    foreach (var corner in corners)
                    {
                        var place = (first + corner) * buffer.stride;
                        triangles.Add(basePoint + (buffer.stride == 2
                                                       ? BitConverter.ToUInt16(bytes, place)
                                                       : BitConverter.ToInt32(bytes, place)));
                    }
                }
            }
            return triangles.ToArray();
        }

        private static byte[] ReadBytes(GraphicsBuffer buffer)
        {
            if (buffer == null || !buffer.IsValid()) return null;
            var bytes = new byte[buffer.count * buffer.stride];
            buffer.GetData(bytes);
            return bytes;
        }

        // Unity knows the box around the points, so this notices if a graphics
        // device returns something else
        private static bool IsPlausible(Vector3[] points, Bounds bounds)
        {
            if (points.Length == 0) return false;
            var found = new Bounds(points[0], Vector3.zero);
            foreach (var point in points) found.Encapsulate(point);
            if (bounds.size == Vector3.zero) return found.size != Vector3.zero;
            bounds.Expand(0.01f * bounds.size.magnitude);
            return found.size != Vector3.zero && bounds.Contains(found.min) &&
                   bounds.Contains(found.max);
        }
    }
}
