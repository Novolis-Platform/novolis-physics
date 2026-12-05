using Novolis.Physics.Abstractions;
using System.Numerics;
using Novolis.Math.Geometry;

namespace Novolis.Physics.Ballistics;

/// <summary>
/// Semi-implicit ballistic integration in 3D with uniform <c>−Y</c> gravity and optional quadratic drag.
/// Use <c>Z = 0</c> for planar cannon-style problems (range along +X, height +Y).
/// The frame is East-Up-North when Coriolis is enabled: +X east, +Y up, +Z north.
/// Without <see cref="DragCoefficientLaw"/>, drag uses <see cref="ProjectileProfile.DragCoefficient"/>.
/// </summary>
public sealed class ProjectileBallisticSimulation
{
    private readonly ProjectileSemiImplicitIntegrator _integrator = new();
    private readonly ProjectileProfile? _dragProfile;
    private readonly DragCoefficientLaw? _machDrag;

    /// <summary>Constant-Cd drag when <paramref name="dragProfile"/> is set. Pass <paramref name="machDrag"/> to replace that Cd with a Mach curve.</summary>
    public ProjectileBallisticSimulation(ProjectileProfile? dragProfile = null, DragCoefficientLaw? machDrag = null)
    {
        _dragProfile = dragProfile;
        _machDrag = machDrag;
    }

    /// <summary>Integrates one step. Coriolis is applied only when <see cref="ProjectileBallisticEnvironment.LatitudeDegrees"/> is finite.</summary>
    public ProjectileState Step(ProjectileState state, double dtSeconds, ProjectileBallisticEnvironment environment)
    {
        var gravity = new Vector3(0f, (float)(-state.MassKg * environment.GravityMetersPerSecondSquared), 0f);
        var extra = ComputeDragForce(state, environment) + ComputeCoriolisForce(state, environment);
        var next = _integrator.Step(state, new ForceSample(gravity + extra, Vector3.Zero), dtSeconds);
        return next with { TimeSeconds = state.TimeSeconds + dtSeconds };
    }

    private Vector3 ComputeDragForce(ProjectileState state, ProjectileBallisticEnvironment environment)
    {
        if (_dragProfile is not { } profile || environment.AirDensityKgPerM3 <= 1e-30)
            return Vector3.Zero;

        var vRel = state.Velocity - environment.WindMetersPerSecond;
        var speed = vRel.Length();
        if (speed <= 1e-9)
            return Vector3.Zero;

        var cd = ResolveDragCoefficient(profile, speed, environment);
        var q = 0.5 * environment.AirDensityKgPerM3 * cd * profile.ReferenceAreaM2 * speed * speed;
        return (vRel / speed).Multiply(-q);
    }

    private double ResolveDragCoefficient(ProjectileProfile profile, float speed, ProjectileBallisticEnvironment environment)
    {
        var cd = profile.DragCoefficient;
        if (_machDrag is null || environment.TemperatureKelvin <= 1.0)
            return cd;

        var sound = StandardAtmosphere.SpeedOfSound(environment.TemperatureKelvin);
        if (sound <= 1.0)
            return cd;

        return _machDrag.Evaluate(speed / sound);
    }

    private static Vector3 ComputeCoriolisForce(ProjectileState state, ProjectileBallisticEnvironment environment)
    {
        if (double.IsNaN(environment.LatitudeDegrees))
            return Vector3.Zero;

        var accel = CoriolisAcceleration.EastUpNorth(environment.LatitudeDegrees, state.Velocity);
        return accel.Multiply(state.MassKg);
    }
}
