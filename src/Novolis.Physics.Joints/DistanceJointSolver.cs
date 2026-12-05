using System.Numerics;
using Novolis.Physics.Collision.Simple;

namespace Novolis.Physics.Joints;

/// <summary>Iterative position projection for distance constraints (equal-mass spheres).</summary>
public static class DistanceJointSolver
{
    /// <summary>
    /// Projects distance constraints.
    /// </summary>
    /// <param name="joints">Distance joints to satisfy.</param>
    /// <param name="spheres">Shared particle states.</param>
    /// <param name="iterations">Solver iterations.</param>
    /// <param name="positionSlop">Ignore errors smaller than this (meters).</param>
    /// <param name="maxStrainFraction">
    /// Per-iteration correction cap as a fraction of rest length (ragdoll default 0.35).
    /// Cloth should pass a large value (e.g. 2+) or <see cref="float.PositiveInfinity"/> so fabric does not go doughy under gravity.
    /// </param>
    public static int Solve(
        ReadOnlySpan<DistanceJoint> joints,
        IList<SphereState> spheres,
        int iterations = 8,
        float positionSlop = 1e-4f,
        float maxStrainFraction = 0.35f)
    {
        if (joints.Length == 0 || spheres.Count == 0 || iterations <= 0)
            return 0;

        var strainCap = maxStrainFraction;
        if (float.IsNaN(strainCap) || strainCap <= 0f)
            strainCap = 0.35f;

        var corrections = 0;
        for (var iter = 0; iter < iterations; iter++)
        {
            foreach (var joint in joints)
                corrections += TryCorrectDistanceJoint(joint, spheres, positionSlop, strainCap);
        }

        return corrections;
    }

    private static int TryCorrectDistanceJoint(
        DistanceJoint joint,
        IList<SphereState> spheres,
        float positionSlop,
        float strainCap)
    {
        if ((uint)joint.SphereA >= (uint)spheres.Count || (uint)joint.SphereB >= (uint)spheres.Count)
            return 0;

        if (!TryComputeDistanceCorrection(joint, spheres, positionSlop, strainCap, out var correction))
            return 0;

        ApplyDistanceCorrection(spheres, joint.SphereA, joint.SphereB, correction);
        return 1;
    }

    private static bool TryComputeDistanceCorrection(
        DistanceJoint joint,
        IList<SphereState> spheres,
        float positionSlop,
        float strainCap,
        out Vector3 correction)
    {
        correction = default;
        var delta = spheres[joint.SphereB].Position - spheres[joint.SphereA].Position;
        var distSq = delta.LengthSquared();
        if (distSq < 1e-10f)
            return false;

        var dist = MathF.Sqrt(distSq);
        var error = ClampDistanceError(dist - joint.RestLength, joint, positionSlop, strainCap);
        if (error is null)
            return false;

        var strength = System.Math.Clamp(joint.Stiffness, 0f, 1f);
        correction = delta / dist * (error.Value * 0.5f * strength);
        return true;
    }

    private static void ApplyDistanceCorrection(
        IList<SphereState> spheres,
        int sphereA,
        int sphereB,
        Vector3 correction)
    {
        spheres[sphereA].Position += correction;
        spheres[sphereB].Position -= correction;
    }

    private static float? ClampDistanceError(float error, DistanceJoint joint, float positionSlop, float strainCap)
    {
        if (MathF.Abs(error) <= positionSlop)
            return null;

        if (!float.IsPositiveInfinity(strainCap))
        {
            var maxError = joint.RestLength * strainCap;
            error = System.Math.Clamp(error, -maxError, maxError);
        }

        return error;
    }
}
