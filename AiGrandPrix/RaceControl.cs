using System.Collections.Immutable;
using System.Numerics;
using System.Text.Json.Serialization;
using StintegyEVO.Core.Cars;
using StintegyEVO.Core.Racing;
using StintegyEVO.Core.Track;

namespace AiGrandPrix;

/// <summary>The only controls accepted from a driver. Brake takes priority over throttle.</summary>
public readonly record struct DriveCommand(
    float Steering, float Throttle, float Brake, float ErsDeploy = 0, TireCompoundChoice? Pit = null,
    [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)] float ErsHarvest = 0)
{
    internal bool IsValid => Steering is >= -1 and <= 1
        && Throttle is >= 0 and <= 1 && Brake is >= 0 and <= 1
        && ErsDeploy is >= 0 and <= 1 && ErsHarvest is >= 0 and <= 1 &&
        (Pit is null || Enum.IsDefined(Pit.Value));

    internal float Deployment => Brake == 0 && Throttle > 0 && ErsHarvest == 0 ? ErsDeploy : 0;

    internal DriverInput ToDriverInput(RaceCarSnapshot car)
    {
        float acceleration = Brake > 0
            ? -Brake * car.MaximumBrakeDecelerationMetersPerSecondSquared
            : Throttle * car.Capabilities.MaxDriveAcceleration;
        return new DriverInput(Steering * car.Steering.MaxSteerAngleRadians, acceleration);
    }
}

public interface IGrandPrixDriver
{
    DriveCommand Drive(in RaceObservation observation);
}

public sealed class CircuitView(TrackData track, IReadOnlyList<StraightModeZone>? straightModeZones = null,
    IReadOnlyList<BrakeBalanceZone>? brakeBalanceZones = null)
{
    public float LengthMeters => track.LengthMeters;
    public float StartingLineS => track.StartingLineS;
    public IReadOnlyList<StraightModeZone>? StraightModeZones => straightModeZones;
    public IReadOnlyList<BrakeBalanceZone>? BrakeBalanceZones => brakeBalanceZones;
    public TrackSample Sample(float s) => track.Sample(s);
}

public readonly record struct PublicCar(
    string Id, Vector2 Position, Vector2 Velocity, float HeadingRadians, float Speed,
    float TrackS, float TrackD, float RaceDistanceMeters, PitPhase PitPhase);

public readonly record struct RaceObservation(
    int Tick, double TimeSeconds, float DeltaSeconds, RaceCarSnapshot Self, int CompletedLaps,
    PitPhase PitPhase, CircuitView Track, ImmutableArray<PublicCar> Cars, RaceModesView? RaceModes = null,
    int? RaceLaps = null, float? HeldFrontBrakeShare = null);
