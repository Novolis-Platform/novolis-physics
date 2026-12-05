using System.Numerics;
using Novolis.Physics.Collision.Simple;
using Novolis.Physics.Joints;

namespace Novolis.Physics.Cloth;

/// <summary>
/// Mesh-cutting for cloth distance-joint graphs. All cut kinds (blade, blast, custom)
/// go through the same sever path so explosion fragmentation can reuse sword logic.
/// </summary>
/// <remarks>
/// Architecture for advanced damage:
/// <list type="number">
/// <item><description>Topology edit = remove <see cref="DistanceJoint"/> entries (never invent a second constraint stack).</description></item>
/// <item><description>Sword / knife = <see cref="CutWithBlade"/> (segment–segment capture).</description></item>
/// <item><description>Explosion = <see cref="CutWithBlast"/> (+ optional <see cref="ApplyBlastImpulse"/>); call repeatedly or with multiple blasts for multi-fragment shatter.</description></item>
/// <item><description>Future islands / separate pieces = connected-component labeling over remaining joints (not required for a two-piece sword split).</description></item>
/// </list>
/// </remarks>
public static class ClothCutOps
{
    /// <summary>
    /// Removes joints for which <paramref name="shouldSever"/> returns true.
    /// Predicate receives the joint and the current endpoints.
    /// </summary>
    public static ClothCutResult SeverWhere(
        IList<DistanceJoint> joints,
        IList<SphereState> spheres,
        Func<DistanceJoint, Vector3, Vector3, bool> shouldSever)
    {
        ArgumentNullException.ThrowIfNull(joints);
        ArgumentNullException.ThrowIfNull(spheres);
        ArgumentNullException.ThrowIfNull(shouldSever);

        var write = 0;
        var severed = 0;
        for (var read = 0; read < joints.Count; read++)
        {
            var joint = joints[read];
            if (TryRetainJoint(joints, spheres, shouldSever, joint, read, ref write))
                continue;

            severed++;
        }

        TrimJointTail(joints, write);
        return new ClothCutResult(severed, joints.Count);
    }

    private static bool TryRetainJoint(
        IList<DistanceJoint> joints,
        IList<SphereState> spheres,
        Func<DistanceJoint, Vector3, Vector3, bool> shouldSever,
        DistanceJoint joint,
        int read,
        ref int write)
    {
        if ((uint)joint.SphereA >= (uint)spheres.Count || (uint)joint.SphereB >= (uint)spheres.Count)
            return false;

        var a = spheres[joint.SphereA].Position;
        var b = spheres[joint.SphereB].Position;
        if (shouldSever(joint, a, b))
            return false;

        if (write != read)
            joints[write] = joint;
        write++;
        return true;
    }

    private static void TrimJointTail(IList<DistanceJoint> joints, int write)
    {
        while (joints.Count > write)
            joints.RemoveAt(joints.Count - 1);
    }

    /// <summary>Severs every joint whose particle-pair segment comes within the blade volume.</summary>
    public static ClothCutResult CutWithBlade(
        IList<DistanceJoint> joints,
        IList<SphereState> spheres,
        in ClothBlade blade)
    {
        var heel = blade.Heel;
        var tip = blade.Tip;
        var thickness = blade.HalfThickness;
        var thicknessSq = thickness * thickness;

        return SeverWhere(joints, spheres, (_, a, b) =>
            SegmentSegmentDistanceSquared(a, b, heel, tip) <= thicknessSq);
    }

    /// <summary>
    /// Severs joints whose midpoint lies inside the blast radius.
    /// Scales to explosions: invoke once for a grenade, or many overlapping blasts for shatter.
    /// </summary>
    public static ClothCutResult CutWithBlast(
        IList<DistanceJoint> joints,
        IList<SphereState> spheres,
        in ClothBlast blast)
    {
        var center = blast.Epicenter;
        var radiusSq = blast.Radius * blast.Radius;

        return SeverWhere(joints, spheres, (_, a, b) =>
        {
            var mid = (a + b) * 0.5f;
            return (mid - center).LengthSquared() <= radiusSq;
        });
    }

    /// <summary>
    /// Adds an outward velocity kick to free particles near the blast epicenter.
    /// Call after <see cref="CutWithBlast"/> for an explosion that both tears and flings fabric.
    /// </summary>
    public static int ApplyBlastImpulse(
        IList<SphereState> spheres,
        in ClothBlast blast,
        ReadOnlySpan<int> pinnedIndices = default)
    {
        ArgumentNullException.ThrowIfNull(spheres);
        if (blast.ImpulseSpeed <= 1e-6f)
            return 0;

        var affected = 0;
        var radius = blast.Radius;
        var radiusSq = radius * radius;
        for (var i = 0; i < spheres.Count; i++)
        {
            if (IsPinned(i, pinnedIndices))
                continue;

            var delta = spheres[i].Position - blast.Epicenter;
            var dSq = delta.LengthSquared();
            if (dSq > radiusSq)
                continue;

            if (ApplyBlastImpulseToSphere(spheres, i, delta, dSq, blast, radius))
                affected++;
        }

        return affected;
    }

    private static bool ApplyBlastImpulseToSphere(
        IList<SphereState> spheres,
        int index,
        Vector3 delta,
        float distSq,
        in ClothBlast blast,
        float radius)
    {
        var (direction, falloff) = BlastDirectionAndFalloff(delta, distSq, radius);
        spheres[index].Velocity += direction * (blast.ImpulseSpeed * falloff);
        spheres[index].IsSleeping = false;
        return true;
    }

    private static (Vector3 Direction, float Falloff) BlastDirectionAndFalloff(Vector3 delta, float distSq, float radius)
    {
        if (distSq < 1e-10f)
            return (Vector3.UnitY, 1f);

        var dist = MathF.Sqrt(distSq);
        return (delta / dist, 1f - dist / radius);
    }

    /// <summary>Minimum distance between two finite segments, squared.</summary>
    public static float SegmentSegmentDistanceSquared(Vector3 p1, Vector3 q1, Vector3 p2, Vector3 q2)
    {
        SegmentSegmentDistanceSquaredCore(p1, q1, p2, q2, out var closest1, out var closest2);
        return (closest1 - closest2).LengthSquared();
    }

    private static void SegmentSegmentDistanceSquaredCore(
        Vector3 p1,
        Vector3 q1,
        Vector3 p2,
        Vector3 q2,
        out Vector3 closest1,
        out Vector3 closest2)
    {
        const float eps = 1e-8f;
        var d1 = q1 - p1;
        var d2 = q2 - p2;
        var r = p1 - p2;
        var a = Vector3.Dot(d1, d1);
        var e = Vector3.Dot(d2, d2);
        var f = Vector3.Dot(d2, r);

        if (a <= eps && e <= eps)
        {
            closest1 = p1;
            closest2 = p2;
            return;
        }

        ComputeSegmentParameters(a, e, d1, d2, r, f, eps, out var s, out var t);
        closest1 = p1 + d1 * s;
        closest2 = p2 + d2 * t;
    }

    private static void ComputeSegmentParameters(
        float a,
        float e,
        Vector3 d1,
        Vector3 d2,
        Vector3 r,
        float f,
        float eps,
        out float s,
        out float t)
    {
        if (a <= eps)
        {
            s = 0f;
            t = System.Math.Clamp(f / e, 0f, 1f);
            return;
        }

        var c = Vector3.Dot(d1, r);
        if (e <= eps)
        {
            t = 0f;
            s = System.Math.Clamp(-c / a, 0f, 1f);
            return;
        }

        var b = Vector3.Dot(d1, d2);
        var denom = a * e - b * b;
        s = denom != 0f ? System.Math.Clamp((b * f - c * e) / denom, 0f, 1f) : 0f;
        t = (b * s + f) / e;
        ClampSegmentT(ref s, ref t, a, b, c, e, f);
    }

    private static void ClampSegmentT(ref float s, ref float t, float a, float b, float c, float e, float f)
    {
        if (t >= 0f && t <= 1f)
            return;

        if (t < 0f)
        {
            t = 0f;
            s = System.Math.Clamp(-c / a, 0f, 1f);
            return;
        }

        t = 1f;
        s = System.Math.Clamp((b - c) / a, 0f, 1f);
    }

    private static bool IsPinned(int index, ReadOnlySpan<int> pinned)
    {
        foreach (var p in pinned)
        {
            if (p == index)
                return true;
        }

        return false;
    }
}
