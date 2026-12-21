using System.Numerics;
using StintegyEVO.Core.Racing;
using StintegyEVO.Core.Track;

namespace AiGrandPrix;

/// <summary>The official local demonstration driver, based on the upstream centreline example.</summary>
internal sealed class BaselineDriver(bool makesPitStop, float topSpeed, float deploy) : IGrandPrixDriver
{
    private const float PassingOffset = -3.4f;
    private int _pitStopsRequested;

    public DriveCommand Drive(in RaceObservation observation)
    {
        RaceCarSnapshot car = observation.Self;
        CircuitView track = observation.Track;
        float lookahead = 12f + 0.6f * car.SpeedMetersPerSecond;
        TrackSample aim = track.Sample(car.TrackS + lookahead);
        float lane = 0f;
        float target = topSpeed;
        foreach (PublicCar other in observation.Cars)
        {
            if (other.Id == car.Id)
                continue;
            float gap = other.RaceDistanceMeters - car.RaceDistanceMeters;
            if (gap is < -14f or > 65f)
                continue;
            if (other.PitPhase is not (PitPhase.Racing or PitPhase.Requested))
                lane = PassingOffset;
            else if (gap > 0f && MathF.Abs(other.TrackD - car.TrackD) < 3f)
                target = MathF.Min(target, other.Speed + MathF.Max(0f, gap - 12f) * 0.6f);
        }

        Vector2 displacement = aim.Center + aim.Normal * lane - car.Position;
        float left = -MathF.Sin(car.HeadingRadians) * displacement.X + MathF.Cos(car.HeadingRadians) * displacement.Y;
        float curvature = 2f * left / MathF.Max(displacement.LengthSquared(), 1f);
        for (float d = 0f; d <= 200f; d += 10f)
        {
            float curve = MathF.Abs(track.Sample(car.TrackS + d).Curvature);
            target = MathF.Min(target, MathF.Sqrt(14f / MathF.Max(curve, 1e-4f)));
        }

        float acceleration = Math.Clamp(2f * (target - car.SpeedMetersPerSecond), -20f, 12f);
        float steering = car.Steering.AngleFor(curvature) / car.Steering.MaxSteerAngleRadians;
        float throttle = Math.Clamp(acceleration / car.Capabilities.MaxDriveAcceleration, 0f, 1f);
        float brake = Math.Clamp(-acceleration / car.MaximumBrakeDecelerationMetersPerSecondSquared, 0f, 1f);

        if (observation.PitPhase is PitPhase.Entry or PitPhase.Lane or PitPhase.Service or PitPhase.Exit)
            _pitStopsRequested = 1;
        TireCompoundChoice? pit = makesPitStop && _pitStopsRequested == 0
            ? TireCompoundChoice.Hard : null;
        return new DriveCommand(steering, throttle, brake, deploy, pit);
    }
}
