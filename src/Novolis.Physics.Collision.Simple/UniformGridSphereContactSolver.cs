using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;

namespace Novolis.Physics.Collision.Simple;

/// <summary>Uniform-grid sphere–sphere separation with SIMD distance tests and cell-centric pair loops.</summary>
public sealed class UniformGridSphereContactSolver
{
    private readonly Dictionary<int, List<int>> _cells = new();
    private readonly Stack<List<int>> _cellPool = new();

    /// <summary>Pair-resolution statistics from one solve pass.</summary>
    public readonly struct Result
    {
        /// <summary>Number of sphere pairs examined.</summary>
        public int PairChecks { get; init; }

        /// <summary>Number of separating contacts resolved.</summary>
        public int Contacts { get; init; }
    }

    /// <summary>Resolves sphere–sphere overlaps on a uniform grid broad-phase.</summary>
    public Result Resolve(
        SphereSoA spheres,
        float radius,
        float gridCellSize,
        float restitution,
        bool applyImpulses,
        bool awakePairsOnly,
        float separationScale = 1.001f)
    {
        var minDiameter = radius * 2f * separationScale;
        var minDistSq = minDiameter * minDiameter;

        var pairChecks = 0;
        var contacts = 0;
        BuildGrid(spheres, gridCellSize);

        foreach (var (key, indices) in _cells)
        {
            var cx = key / 4096;
            var cz = key % 4096;
            contacts += ResolveCellPairs(
                spheres, indices, minDistSq, minDiameter, restitution, applyImpulses, awakePairsOnly, ref pairChecks);
            contacts += ResolveNeighborCells(
                spheres, cx, cz, minDistSq, minDiameter, restitution, applyImpulses, awakePairsOnly, ref pairChecks);
        }

        return new Result { PairChecks = pairChecks, Contacts = contacts };
    }

    private int ResolveCellPairs(
        SphereSoA spheres,
        List<int> indices,
        float minDistSq,
        float minDiameter,
        float restitution,
        bool applyImpulses,
        bool awakePairsOnly,
        ref int pairChecks)
    {
        var contacts = 0;
        var n = indices.Count;
        for (var a = 0; a < n; a++)
        {
            var i = indices[a];
            var j0 = a + 1;
            if (j0 >= n)
                continue;

            contacts += ResolveSimdBlock(
                spheres,
                i,
                indices,
                j0,
                n,
                minDistSq,
                minDiameter,
                restitution,
                applyImpulses,
                awakePairsOnly,
                ref pairChecks);
        }

        return contacts;
    }

    private int ResolveNeighborCells(
        SphereSoA spheres,
        int cx,
        int cz,
        float minDistSq,
        float minDiameter,
        float restitution,
        bool applyImpulses,
        bool awakePairsOnly,
        ref int pairChecks)
    {
        var contacts = 0;
        contacts += ResolveAcrossCells(
            spheres, cx, cz, 1, 0, minDistSq, minDiameter, restitution, applyImpulses, awakePairsOnly, ref pairChecks);
        contacts += ResolveAcrossCells(
            spheres, cx, cz, 0, 1, minDistSq, minDiameter, restitution, applyImpulses, awakePairsOnly, ref pairChecks);
        contacts += ResolveAcrossCells(
            spheres, cx, cz, 1, 1, minDistSq, minDiameter, restitution, applyImpulses, awakePairsOnly, ref pairChecks);
        contacts += ResolveAcrossCells(
            spheres, cx, cz, 1, -1, minDistSq, minDiameter, restitution, applyImpulses, awakePairsOnly, ref pairChecks);
        return contacts;
    }

    private int ResolveAcrossCells(
        SphereSoA spheres,
        int cx,
        int cz,
        int dx,
        int dz,
        float minDistSq,
        float minDiameter,
        float restitution,
        bool applyImpulses,
        bool awakePairsOnly,
        ref int pairChecks)
    {
        if (!_cells.TryGetValue(CellKey(cx + dx, cz + dz), out var other) || other.Count == 0)
            return 0;

        if (!_cells.TryGetValue(CellKey(cx, cz), out var self) || self.Count == 0)
            return 0;

        var contacts = 0;
        for (var a = 0; a < self.Count; a++)
        {
            var i = self[a];
            for (var b = 0; b < other.Count; b++)
            {
                var j = other[b];
                pairChecks++;
                if (TrySeparate(
                        spheres,
                        i,
                        j,
                        minDistSq,
                        minDiameter,
                        restitution,
                        applyImpulses,
                        awakePairsOnly))
                    contacts++;
            }
        }

        return contacts;
    }

    private int ResolveSimdBlock(
        SphereSoA spheres,
        int i,
        List<int> indices,
        int jStart,
        int n,
        float minDistSq,
        float minDiameter,
        float restitution,
        bool applyImpulses,
        bool awakePairsOnly,
        ref int pairChecks)
    {
        var simdContext = CreateSimdContext(spheres, i, minDistSq);
        var contacts = 0;
        var j = jStart;
        for (; j + 3 < n; j += 4)
        {
            pairChecks += 4;
            contacts += ResolveSimdHits(
                spheres,
                i,
                indices,
                j,
                minDistSq,
                minDiameter,
                restitution,
                applyImpulses,
                awakePairsOnly,
                simdContext);
        }

        contacts += ResolveScalarTail(
            spheres,
            i,
            indices,
            j,
            n,
            minDistSq,
            minDiameter,
            restitution,
            applyImpulses,
            awakePairsOnly,
            ref pairChecks);
        return contacts;
    }

    private static (Vector128<float> Px, Vector128<float> Py, Vector128<float> Pz, Vector128<float> MinDist) CreateSimdContext(
        SphereSoA spheres,
        int i,
        float minDistSq)
    {
        var pxV = Vector128.Create(spheres.PosX[i]);
        var pyV = Vector128.Create(spheres.PosY[i]);
        var pzV = Vector128.Create(spheres.PosZ[i]);
        var minDistV = Vector128.Create(minDistSq);
        return (pxV, pyV, pzV, minDistV);
    }

    private static int ResolveScalarTail(
        SphereSoA spheres,
        int i,
        List<int> indices,
        int jStart,
        int n,
        float minDistSq,
        float minDiameter,
        float restitution,
        bool applyImpulses,
        bool awakePairsOnly,
        ref int pairChecks)
    {
        var contacts = 0;
        for (var j = jStart; j < n; j++)
        {
            pairChecks++;
            if (TrySeparate(
                    spheres,
                    i,
                    indices[j],
                    minDistSq,
                    minDiameter,
                    restitution,
                    applyImpulses,
                    awakePairsOnly))
                contacts++;
        }

        return contacts;
    }

    private static int ResolveSimdHits(
        SphereSoA spheres,
        int i,
        List<int> indices,
        int j,
        float minDistSq,
        float minDiameter,
        float restitution,
        bool applyImpulses,
        bool awakePairsOnly,
        (Vector128<float> Px, Vector128<float> Py, Vector128<float> Pz, Vector128<float> MinDist) simdContext)
    {
        var j0 = indices[j];
        var j1 = indices[j + 1];
        var j2 = indices[j + 2];
        var j3 = indices[j + 3];

        var dx = Vector128.Create(spheres.PosX[j0], spheres.PosX[j1], spheres.PosX[j2], spheres.PosX[j3]) - simdContext.Px;
        var dy = Vector128.Create(spheres.PosY[j0], spheres.PosY[j1], spheres.PosY[j2], spheres.PosY[j3]) - simdContext.Py;
        var dz = Vector128.Create(spheres.PosZ[j0], spheres.PosZ[j1], spheres.PosZ[j2], spheres.PosZ[j3]) - simdContext.Pz;
        var distSq = dx * dx + dy * dy + dz * dz;
        var hit = Vector128.LessThan(distSq, simdContext.MinDist).AsInt32();

        var contacts = 0;
        if (hit.GetElement(0) != 0 && TrySeparate(
                spheres, i, j0, minDistSq, minDiameter, restitution, applyImpulses, awakePairsOnly))
            contacts++;
        if (hit.GetElement(1) != 0 && TrySeparate(
                spheres, i, j1, minDistSq, minDiameter, restitution, applyImpulses, awakePairsOnly))
            contacts++;
        if (hit.GetElement(2) != 0 && TrySeparate(
                spheres, i, j2, minDistSq, minDiameter, restitution, applyImpulses, awakePairsOnly))
            contacts++;
        if (hit.GetElement(3) != 0 && TrySeparate(
                spheres, i, j3, minDistSq, minDiameter, restitution, applyImpulses, awakePairsOnly))
            contacts++;
        return contacts;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool TrySeparate(
        SphereSoA spheres,
        int i,
        int j,
        float minDistSq,
        float minDiameter,
        float restitution,
        bool applyImpulses,
        bool awakePairsOnly)
    {
        if (awakePairsOnly && (spheres.Sleeping[i] || spheres.Sleeping[j]))
            return false;

        if (!TryGetSeparationAxis(spheres, i, j, minDistSq, minDiameter, out var dx, out var dy, out var dz, out var overlap))
            return false;

        ApplyPositionalSeparation(spheres, i, j, dx, dy, dz, overlap);

        if (applyImpulses && !spheres.Sleeping[i] && !spheres.Sleeping[j])
            ApplyContactImpulse(spheres, i, j, dx, dy, dz, restitution);

        return true;
    }

    private static bool TryGetSeparationAxis(
        SphereSoA spheres,
        int i,
        int j,
        float minDistSq,
        float minDiameter,
        out float dx,
        out float dy,
        out float dz,
        out float overlap)
    {
        dx = spheres.PosX[j] - spheres.PosX[i];
        dy = spheres.PosY[j] - spheres.PosY[i];
        dz = spheres.PosZ[j] - spheres.PosZ[i];
        var distSq = dx * dx + dy * dy + dz * dz;
        if (distSq >= minDistSq)
        {
            overlap = 0f;
            return false;
        }

        if (distSq < 1e-10f)
        {
            dx = 1f;
            dy = 0f;
            dz = 0f;
            overlap = minDiameter;
            return true;
        }

        var dist = MathF.Sqrt(distSq);
        var invDist = 1f / dist;
        overlap = minDiameter - dist;
        dx *= invDist;
        dy *= invDist;
        dz *= invDist;
        return true;
    }

    private static void ApplyPositionalSeparation(
        SphereSoA spheres,
        int i,
        int j,
        float dx,
        float dy,
        float dz,
        float overlap)
    {
        var push = overlap * 0.5f;
        spheres.PosX[i] -= dx * push;
        spheres.PosY[i] -= dy * push;
        spheres.PosZ[i] -= dz * push;
        spheres.PosX[j] += dx * push;
        spheres.PosY[j] += dy * push;
        spheres.PosZ[j] += dz * push;
    }

    private static void ApplyContactImpulse(
        SphereSoA spheres,
        int i,
        int j,
        float dx,
        float dy,
        float dz,
        float restitution)
    {
        if (!TryComputeClosingImpulse(spheres, i, j, dx, dy, dz, restitution, out var impulse))
            return;

        ApplyImpulseToPair(spheres, i, j, dx, dy, dz, impulse);
    }

    private static bool TryComputeClosingImpulse(
        SphereSoA spheres,
        int i,
        int j,
        float dx,
        float dy,
        float dz,
        float restitution,
        out float impulse)
    {
        var rvx = spheres.VelX[j] - spheres.VelX[i];
        var rvy = spheres.VelY[j] - spheres.VelY[i];
        var rvz = spheres.VelZ[j] - spheres.VelZ[i];
        var vn = rvx * dx + rvy * dy + rvz * dz;
        if (vn >= 0f)
        {
            impulse = 0f;
            return false;
        }

        impulse = -(1f + restitution) * vn * 0.5f;
        return true;
    }

    private static void ApplyImpulseToPair(
        SphereSoA spheres,
        int i,
        int j,
        float dx,
        float dy,
        float dz,
        float impulse)
    {
        spheres.VelX[i] -= dx * impulse;
        spheres.VelY[i] -= dy * impulse;
        spheres.VelZ[i] -= dz * impulse;
        spheres.VelX[j] += dx * impulse;
        spheres.VelY[j] += dy * impulse;
        spheres.VelZ[j] += dz * impulse;
    }

    private void BuildGrid(SphereSoA spheres, float cellSize)
    {
        foreach (var list in _cells.Values)
        {
            list.Clear();
            _cellPool.Push(list);
        }

        _cells.Clear();

        var invCell = 1f / cellSize;
        for (var i = 0; i < spheres.Count; i++)
        {
            var key = CellKey(
                (int)MathF.Floor(spheres.PosX[i] * invCell),
                (int)MathF.Floor(spheres.PosZ[i] * invCell));

            if (!_cells.TryGetValue(key, out var list))
            {
                list = _cellPool.Count > 0 ? _cellPool.Pop() : new List<int>(8);
                _cells[key] = list;
            }

            list.Add(i);
        }
    }

    private static int CellKey(int cellX, int cellZ) => cellX * 4096 + cellZ;
}
