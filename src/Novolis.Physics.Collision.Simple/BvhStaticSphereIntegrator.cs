using Novolis.Physics.Abstractions;
using System.Numerics;
using Novolis.Math.Geometry;

namespace Novolis.Physics.Collision.Simple;

/// <summary>
/// Integrates a sphere against a static <see cref="BvhStaticWorld"/> with optional uniform acceleration,
/// optional isotropic linear drag, and Newton restitution at contacts.
/// </summary>
public static class BvhStaticSphereIntegrator
{
    /// <summary>Separation after contact to reduce immediate re-hit / numeric creep through thin geometry.</summary>
    public const double DefaultSurfaceEpsilon = 4e-4;

    /// <summary>Isotropic linear drag acceleration <c>a = −k v</c> with <paramref name="dragPerSecond"/> in 1/s.</summary>
    public static Vector3 LinearDragAcceleration(in Vector3 velocityMps, double dragPerSecond) =>
        velocityMps.Multiply(-dragPerSecond);

    /// <summary>Same as the <c>double dtSeconds</c> overload using <paramref name="dt"/>.<see cref="TimeSpan.TotalSeconds"/>.</summary>
    public static int AdvanceOneStep(
        BvhStaticWorld world,
        ref Vector3 centerM,
        ref Vector3 velocityMps,
        double radiusM,
        TimeSpan dt,
        double surfaceEpsilon = DefaultSurfaceEpsilon,
        int maxReflectionsPerStep = 96,
        double normalRestitution = 1.0) =>
        AdvanceOneStep(
            world,
            ref centerM,
            ref velocityMps,
            radiusM,
            ToStepSeconds(dt),
            surfaceEpsilon,
            maxReflectionsPerStep,
            normalRestitution);

    /// <summary>
    /// Advances the sphere for <paramref name="dtSeconds"/> with velocity updated at contacts using
    /// <see cref="SphereContactKinematics.ReflectWithRestitution"/>. Returns the number of wall resolutions
    /// (including grazing / multi-hit substeps), not a macroscopic bounce count.
    /// </summary>
    public static int AdvanceOneStep(
        BvhStaticWorld world,
        ref Vector3 centerM,
        ref Vector3 velocityMps,
        double radiusM,
        double dtSeconds,
        double surfaceEpsilon = DefaultSurfaceEpsilon,
        int maxReflectionsPerStep = 96,
        double normalRestitution = 1.0)
    {
        var dtRem = dtSeconds;
        var reflections = 0;
        var grazingStuck = 0;
        while (dtRem > 1e-14 && reflections < maxReflectionsPerStep)
        {
            if (TryAdvanceFreeMotion(ref centerM, velocityMps, dtRem, out var displacement, out var len))
                break;

            var sphere = new Sphere(centerM, (float)radiusM);
            if (!world.SweepSphere(in sphere, displacement, out var hit))
            {
                centerM += displacement;
                break;
            }

            var frac = hit.Distance / len;
            if (frac <= 1e-12)
            {
                reflections += ResolveGrazingHit(
                    ref centerM,
                    ref velocityMps,
                    ref grazingStuck,
                    displacement,
                    hit,
                    surfaceEpsilon,
                    normalRestitution);
                continue;
            }

            grazingStuck = 0;
            dtRem *= 1.0 - frac;
            ApplyContactReflection(ref centerM, ref velocityMps, hit, surfaceEpsilon, normalRestitution);
            reflections++;
        }

        return reflections;
    }

    private static bool TryAdvanceFreeMotion(
        ref Vector3 centerM,
        Vector3 velocityMps,
        double dtRem,
        out Vector3 displacement,
        out double len)
    {
        displacement = velocityMps.Multiply(dtRem);
        len = displacement.Length();
        return len < 1e-30;
    }

    private static int ResolveGrazingHit(
        ref Vector3 centerM,
        ref Vector3 velocityMps,
        ref int grazingStuck,
        Vector3 displacement,
        in HitInfo hit,
        double surfaceEpsilon,
        double normalRestitution)
    {
        if (++grazingStuck > 32)
        {
            centerM += displacement.Multiply(1e-8);
            return 0;
        }

        ApplyContactReflection(ref centerM, ref velocityMps, hit, surfaceEpsilon, normalRestitution);
        return 1;
    }

    private static void ApplyContactReflection(
        ref Vector3 centerM,
        ref Vector3 velocityMps,
        in HitInfo hit,
        double surfaceEpsilon,
        double normalRestitution)
    {
        centerM = hit.Point + hit.Normal.Multiply(surfaceEpsilon);
        velocityMps = SphereContactKinematics.ReflectWithRestitution(velocityMps, hit.Normal, normalRestitution);
    }

    /// <summary>Same as the <c>double dtSeconds</c> overload using <paramref name="dt"/>.<see cref="TimeSpan.TotalSeconds"/>.</summary>
    public static int AdvanceWithUniformAccelerationAndLinearDrag(
        BvhStaticWorld world,
        ref Vector3 centerM,
        ref Vector3 velocityMps,
        double radiusM,
        TimeSpan dt,
        Vector3 uniformAccelerationMps2,
        double linearDragPerSecond,
        int substepsPerStep = 10,
        double surfaceEpsilon = DefaultSurfaceEpsilon,
        int maxReflectionsPerSubstep = 64,
        double normalRestitution = 1.0) =>
        AdvanceWithUniformAccelerationAndLinearDrag(
            world,
            ref centerM,
            ref velocityMps,
            radiusM,
            ToStepSeconds(dt),
            uniformAccelerationMps2,
            linearDragPerSecond,
            substepsPerStep,
            surfaceEpsilon,
            maxReflectionsPerSubstep,
            normalRestitution);

    /// <summary>
    /// Each sub-step: optional linear drag on velocity, then uniform acceleration, then sphere sweep integration.
    /// </summary>
    public static int AdvanceWithUniformAccelerationAndLinearDrag(
        BvhStaticWorld world,
        ref Vector3 centerM,
        ref Vector3 velocityMps,
        double radiusM,
        double dtSeconds,
        Vector3 uniformAccelerationMps2,
        double linearDragPerSecond,
        int substepsPerStep = 10,
        double surfaceEpsilon = DefaultSurfaceEpsilon,
        int maxReflectionsPerSubstep = 64,
        double normalRestitution = 1.0)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(substepsPerStep, 1);
        var sub = dtSeconds / substepsPerStep;
        var reflections = 0;
        for (var j = 0; j < substepsPerStep; j++)
        {
            if (linearDragPerSecond > 0)
            {
                var d = linearDragPerSecond * sub;
                velocityMps = d < 0.999 ? velocityMps.Multiply(1.0 - d) : Vector3.Zero;
            }

            velocityMps += uniformAccelerationMps2.Multiply(sub);
            reflections += AdvanceOneStep(
                world,
                ref centerM,
                ref velocityMps,
                radiusM,
                sub,
                surfaceEpsilon,
                maxReflectionsPerSubstep,
                normalRestitution);
        }

        return reflections;
    }

    private static double ToStepSeconds(TimeSpan dt)
    {
        if (dt < TimeSpan.Zero)
            throw new ArgumentOutOfRangeException(nameof(dt), "Integration step must be non-negative.");
        return dt.TotalSeconds;
    }
}
