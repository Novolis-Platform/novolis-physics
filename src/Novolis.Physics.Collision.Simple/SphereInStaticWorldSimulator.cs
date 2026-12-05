using System.Numerics;

namespace Novolis.Physics.Collision.Simple;

/// <summary>Integrates many equal-radius spheres against a static BVH world with pairwise grid resolution.</summary>
public sealed class SphereInStaticWorldSimulator
{
    private readonly UniformGridSphereContactSolver _contactSolver = new();
    private readonly SphereSoA _soa = new();
    private bool _pileSettled;

    /// <summary>Options.</summary>
    public SphereInStaticWorldOptions Options { get; set; } = new();
/// <summary>LastStats.</summary>

    public SphereSimulationStats LastStats { get; private set; }

    /// <summary>MarkPileUnsettled operation.</summary>
    public void ResetPileState() => _pileSettled = false;
/// <summary>Step operation.</summary>

    public void MarkPileUnsettled() => _pileSettled = false;

    /// <summary>Step operation.</summary>
    public void Step(
        BvhStaticWorld staticWorld,
        IList<SphereState> spheres,
        InteriorClampVolume interior,
        float deltaSeconds)
    {
        var stats = new SphereSimulationStats();
        if (deltaSeconds <= 0f || spheres.Count == 0)
        {
            LastStats = stats;
            return;
        }

        var opts = Options;
        var radius = opts.Radius;
        var gridCell = radius * opts.GridCellRadiusScale;
        var subSteps = SubStepsForCount(spheres.Count);
        var impulseIterations = SolveIterationsForCount(spheres.Count);
        stats.PhysicsSubSteps = subSteps;

        var integrationCounts = IntegrateAndCountSpheres(staticWorld, spheres, deltaSeconds, opts, radius, subSteps, ref stats);
        stats.ActiveCount = integrationCounts.Active;
        stats.SleepingCount = integrationCounts.Sleeping;

        TryResolveSphereContacts(spheres, integrationCounts.Active, impulseIterations, radius, gridCell, opts.SphereRestitution, ref stats);
        stats.ClampedCount = ClampAllSpheres(spheres, interior, opts);

        LastStats = stats;
    }

    private (int Active, int Sleeping) IntegrateAndCountSpheres(
        BvhStaticWorld staticWorld,
        IList<SphereState> spheres,
        float deltaSeconds,
        SphereInStaticWorldOptions opts,
        float radius,
        int subSteps,
        ref SphereSimulationStats stats)
    {
        var activeCount = 0;
        var sleepingCount = 0;
        foreach (var sphere in spheres)
        {
            UpdateSleeping(sphere, opts);
            if (sphere.IsSleeping)
            {
                sleepingCount++;
                continue;
            }

            IntegrateAwakeSphere(
                staticWorld,
                sphere,
                deltaSeconds,
                opts,
                radius,
                subSteps,
                ref stats,
                ref activeCount,
                ref sleepingCount);
        }

        return (activeCount, sleepingCount);
    }

    private static void IntegrateAwakeSphere(
        BvhStaticWorld staticWorld,
        SphereState sphere,
        float deltaSeconds,
        SphereInStaticWorldOptions opts,
        float radius,
        int subSteps,
        ref SphereSimulationStats stats,
        ref int activeCount,
        ref int sleepingCount)
    {
        activeCount++;
        stats.IntegratorReflections += RunSphereIntegrator(staticWorld, sphere, deltaSeconds, opts, radius, subSteps);
        ApplyGroundFriction(sphere, deltaSeconds, opts);
        UpdateSleeping(sphere, opts);
        if (!sphere.IsSleeping)
            return;

        sleepingCount++;
        activeCount--;
    }

    private static int RunSphereIntegrator(
        BvhStaticWorld staticWorld,
        SphereState sphere,
        float deltaSeconds,
        SphereInStaticWorldOptions opts,
        float radius,
        int subSteps)
    {
        var pos = sphere.Position;
        var vel = sphere.Velocity;
        var reflections = BvhStaticSphereIntegrator.AdvanceWithUniformAccelerationAndLinearDrag(
            staticWorld,
            ref pos,
            ref vel,
            radius,
            deltaSeconds,
            opts.Gravity,
            opts.LinearDragPerSecond,
            substepsPerStep: subSteps,
            normalRestitution: opts.StaticRestitution);
        ApplySphereMotion(sphere, pos, vel);
        return reflections;
    }

    private static void ApplySphereMotion(SphereState sphere, Vector3 pos, Vector3 vel)
    {
        sphere.Position = pos;
        sphere.Velocity = vel;
    }

    private void TryResolveSphereContacts(
        IList<SphereState> spheres,
        int activeCount,
        int impulseIterations,
        float radius,
        float gridCell,
        float restitution,
        ref SphereSimulationStats stats)
    {
        if (spheres.Count <= 1)
            return;

        if (activeCount == 0 && _pileSettled)
        {
            stats.SphereContactSkipped = true;
            return;
        }

        ResolveSphereOverlaps(spheres, activeCount, impulseIterations, radius, gridCell, restitution, ref stats);
    }

    private static int ClampAllSpheres(
        IList<SphereState> spheres,
        InteriorClampVolume interior,
        SphereInStaticWorldOptions opts)
    {
        var clampedCount = 0;
        foreach (var sphere in spheres)
        {
            if (ClampToInterior(sphere, interior, opts.MaxSpeedMps))
                clampedCount++;
            ClampVelocity(sphere, opts.MaxSpeedMps);
            UpdateSleeping(sphere, opts);
        }

        return clampedCount;
    }

    /// <summary>Depenetrates a slice of newly spawned spheres against the interior volume.</summary>
    public void DepenetrateSpawnedRange(
        IList<SphereState> spheres,
        int startIndex,
        int endIndex,
        InteriorClampVolume interior)
    {
        var count = endIndex - startIndex;
        var iterations = DepenetrateIterationsForSpawnCount(count);
        var radius = Options.Radius;
        RunSpawnDepenetrationPasses(spheres, startIndex, endIndex, iterations, radius);
        FinalizeSpawnedSpheres(spheres, startIndex, endIndex, interior);
    }

    private static int DepenetrateIterationsForSpawnCount(int count) =>
        count switch
        {
            > 50 => 12,
            > 10 => 8,
            _ => 6,
        };

    private static void RunSpawnDepenetrationPasses(
        IList<SphereState> spheres,
        int startIndex,
        int endIndex,
        int iterations,
        float radius)
    {
        for (var iter = 0; iter < iterations; iter++)
        {
            for (var i = startIndex; i < endIndex; i++)
            {
                SeparateSpawnedWithPeers(spheres, i, startIndex, endIndex, radius);
                SeparateSpawnedWithExisting(spheres, i, startIndex, radius);
            }
        }
    }

    private static void SeparateSpawnedWithPeers(
        IList<SphereState> spheres,
        int i,
        int startIndex,
        int endIndex,
        float radius)
    {
        for (var j = i + 1; j < endIndex; j++)
            ApplyPairSeparation(spheres, i, j, radius);
    }

    private static void SeparateSpawnedWithExisting(
        IList<SphereState> spheres,
        int i,
        int startIndex,
        float radius)
    {
        for (var j = 0; j < startIndex; j++)
            ApplyPairSeparation(spheres, i, j, radius);
    }

    private static void ApplyPairSeparation(IList<SphereState> spheres, int i, int j, float radius)
    {
        var a = spheres[i].Position;
        var b = spheres[j].Position;
        SphereOverlapResolution.Separate(ref a, ref b, radius);
        spheres[i].Position = a;
        spheres[j].Position = b;
    }

    private void FinalizeSpawnedSpheres(
        IList<SphereState> spheres,
        int startIndex,
        int endIndex,
        InteriorClampVolume interior)
    {
        var maxSpeed = Options.MaxSpeedMps;
        for (var i = startIndex; i < endIndex; i++)
        {
            ClampToInterior(spheres[i], interior, maxSpeed);
            ClampVelocity(spheres[i], maxSpeed);
        }
    }

    private void ResolveSphereOverlaps(
        IList<SphereState> spheres,
        int activeCount,
        int impulseIterations,
        float radius,
        float gridCell,
        float restitution,
        ref SphereSimulationStats stats)
    {
        var allSleeping = activeCount == 0;
        var positionIters = allSleeping ? 1 : DepenetrateIterationsForCount(spheres.Count);
        var impulseIters = activeCount > 1 ? impulseIterations : 0;
        stats.SphereContactIterations = positionIters + impulseIters;

        _soa.SyncFrom(spheres);
        var frameContacts = RunContactSolverPasses(positionIters, impulseIters, radius, gridCell, restitution, ref stats);
        stats.SphereContacts = frameContacts;
        _soa.SyncTo(spheres);
        UpdatePileSettled(allSleeping, frameContacts);
        ClampVelocitiesAfterImpulses(spheres, impulseIters);
    }

    private int RunContactSolverPasses(
        int positionIters,
        int impulseIters,
        float radius,
        float gridCell,
        float restitution,
        ref SphereSimulationStats stats)
    {
        var frameContacts = 0;
        for (var iter = 0; iter < positionIters; iter++)
            frameContacts += RunContactPass(radius, gridCell, restitution, applyImpulses: false, awakePairsOnly: false, ref stats);

        for (var iter = 0; iter < impulseIters; iter++)
            frameContacts += RunContactPass(radius, gridCell, restitution, applyImpulses: true, awakePairsOnly: true, ref stats);

        return frameContacts;
    }

    private int RunContactPass(
        float radius,
        float gridCell,
        float restitution,
        bool applyImpulses,
        bool awakePairsOnly,
        ref SphereSimulationStats stats)
    {
        var r = _contactSolver.Resolve(_soa, radius, gridCell, restitution, applyImpulses, awakePairsOnly);
        stats.SpherePairChecks += r.PairChecks;
        return r.Contacts;
    }

    private void UpdatePileSettled(bool allSleeping, int frameContacts) =>
        _pileSettled = allSleeping && frameContacts == 0;

    private void ClampVelocitiesAfterImpulses(IList<SphereState> spheres, int impulseIters)
    {
        if (impulseIters <= 0)
            return;

        var maxSpeed = Options.MaxSpeedMps;
        foreach (var sphere in spheres)
            ClampVelocity(sphere, maxSpeed);
    }

    private static void UpdateSleeping(SphereState sphere, SphereInStaticWorldOptions opts) =>
        sphere.IsSleeping = sphere.IsGrounded && sphere.Speed < opts.SleepSpeedThreshold;

    private static void ApplyGroundFriction(SphereState sphere, float deltaSeconds, SphereInStaticWorldOptions opts)
    {
        var floorContactY = opts.FloorHeight + opts.Radius;
        sphere.IsGrounded = sphere.Position.Y <= floorContactY + opts.GroundContactSlack && sphere.Velocity.Y <= 1.2f;
        if (!sphere.IsGrounded)
            return;

        SnapToFloor(sphere, floorContactY);
        ApplyHorizontalGroundFriction(sphere, deltaSeconds, opts);
        ClampGroundedVerticalVelocity(sphere);
    }

    private static void SnapToFloor(SphereState sphere, float floorContactY)
    {
        if (sphere.Position.Y < floorContactY)
            sphere.Position = new Vector3(sphere.Position.X, floorContactY, sphere.Position.Z);
    }

    private static void ApplyHorizontalGroundFriction(
        SphereState sphere,
        float deltaSeconds,
        SphereInStaticWorldOptions opts)
    {
        var horizontalSpeed = MathF.Sqrt(sphere.Velocity.X * sphere.Velocity.X + sphere.Velocity.Z * sphere.Velocity.Z);
        if (horizontalSpeed <= 1e-5f)
            return;

        var scale = MathF.Max(0f, 1f - (float)(opts.GroundFrictionPerSecond * deltaSeconds));
        sphere.Velocity = new Vector3(sphere.Velocity.X * scale, sphere.Velocity.Y, sphere.Velocity.Z * scale);
    }

    private static void ClampGroundedVerticalVelocity(SphereState sphere)
    {
        if (MathF.Abs(sphere.Velocity.Y) < 0.6f)
            sphere.Velocity = new Vector3(sphere.Velocity.X, MathF.Min(sphere.Velocity.Y, 0f), sphere.Velocity.Z);
    }

    private static bool ClampToInterior(SphereState sphere, InteriorClampVolume interior, float maxSpeedMps)
    {
        var before = sphere.Position;
        sphere.Position = ClampPosition(sphere.Position, interior);
        sphere.Velocity = ClampVelocity(sphere.Velocity, maxSpeedMps);
        return (sphere.Position - before).LengthSquared() > 1e-8f;
    }

    private static Vector3 ClampPosition(Vector3 p, InteriorClampVolume b) =>
        new(
            System.Math.Clamp(p.X, b.MinX, b.MaxX),
            System.Math.Clamp(p.Y, b.MinY, b.MaxY),
            System.Math.Clamp(p.Z, b.MinZ, b.MaxZ));

    private static void ClampVelocity(SphereState sphere, float maxSpeedMps) =>
        sphere.Velocity = ClampVelocity(sphere.Velocity, maxSpeedMps);

    private static Vector3 ClampVelocity(Vector3 v, float maxSpeedMps)
    {
        var speed = v.Length();
        if (speed <= maxSpeedMps || speed < 1e-6f)
            return v;

        return v * (maxSpeedMps / speed);
    }

    private static int SubStepsForCount(int count) =>
        count switch
        {
            > 200 => 4,
            > 80 => 8,
            > 30 => 12,
            _ => 16,
        };

    private static int SolveIterationsForCount(int count) =>
        count switch
        {
            > 150 => 1,
            > 50 => 2,
            _ => 3,
        };

    private static int DepenetrateIterationsForCount(int count) =>
        count switch
        {
            > 1000 => 4,
            > 300 => 3,
            > 80 => 2,
            _ => 1,
        };
}
