using System.Numerics;
using StintegyEVO.Core.Cars;
using StintegyEVO.Core.Racing;
using StintegyEVO.Core.Track;

namespace AiGrandPrix;

public enum TireCompoundChoice
{
    Soft,
    Medium,
    Hard,
}

internal static class RaceTires
{
    public static void Fit(RaceCar car, TireCompoundChoice compound)
    {
        var tires = (ICarTires)car.Car;
        string suffix = "/" + compound.ToString().ToLowerInvariant();
        string compoundId = tires.Compounds.Single(option => option.Id.EndsWith(suffix, StringComparison.Ordinal)).Id;
        tires.FitTires(car.State, compoundId);
    }
}

public enum PitPhase
{
    Racing,
    Requested,
    Entry,
    Lane,
    Service,
    Exit,
}

/// <summary>One virtual service lane and stall shared by the whole race.</summary>
public sealed class PitStall
{
    private PitService? _occupant;

    internal bool TryEnter(PitService service)
    {
        if (_occupant is not null)
            return false;
        _occupant = service;
        return true;
    }

    internal void Leave(PitService service)
    {
        if (_occupant == service)
            _occupant = null;
    }
}

/// <summary>
/// Uses a reserved path on Silverstone's existing start/finish straight. The car
/// keeps its normal position, dynamics, collisions and lap timing throughout.
/// </summary>
public sealed class PitService(TrackData track, PitStall? sharedStall = null)
{
    public const float RequestWindowStartMeters = -330f;
    public const float EntryStartMeters = -170f;
    public const float LaneOffsetMeters = 4.25f;
    public const float LaneSpeedLimitMetersPerSecond = 80f / 3.6f;
    public const float StopDurationSeconds = 2.5f;

    private const float LaneStartMeters = -65f;
    private const float ServiceBoxMeters = 30f;
    private const float MergeStartMeters = 85f;
    private const float MergeEndMeters = 215f;
    private const float LaneTargetSpeed = LaneSpeedLimitMetersPerSecond - 3f;
    private const float MaximumManagedSeconds = 35f;
    private const float StationaryThreshold = 0.45f;
    private const float LaneTolerance = 1.4f;

    private readonly PitStall _stall = sharedStall ?? new();
    private float _lineDistance;
    private TireCompoundChoice _requestedCompound;
    private float _stopTime;
    private float _managedTime;

    public PitPhase Phase { get; private set; }

    public bool TryRequest(TireCompoundChoice compound, RaceCarSnapshot car)
    {
        if (Phase != PitPhase.Racing || car.RaceDistanceMeters <= 0f ||
            car.Region != TrackRegion.RacingSurface || !Enum.IsDefined(compound))
            return false;

        TrackSample road = track.Sample(car.TrackS);
        float offset = track.WrapS(car.TrackS - track.StartingLineS);
        if (offset > track.LengthMeters * 0.5f)
            offset -= track.LengthMeters;
        if (offset < RequestWindowStartMeters || offset >= EntryStartMeters ||
            Vector2.Dot(car.Velocity, road.Tangent) <= 1f)
            return false;

        _requestedCompound = compound;
        _lineDistance = car.RaceDistanceMeters - offset;
        Phase = PitPhase.Requested;
        return true;
    }

    /// <summary>Releases a stalled or withdrawn entrant's reservation.</summary>
    public void Cancel()
    {
        _stall.Leave(this);
        _stopTime = 0f;
        _managedTime = 0f;
        Phase = PitPhase.Racing;
    }

    /// <summary>Returns authoritative wheel and pedal commands while the pit lane controls the car.</summary>
    public DriverInput? Apply(RaceCar car, RaceCarSnapshot snapshot, float dt)
    {
        float offset = snapshot.RaceDistanceMeters - _lineDistance;
        if (Phase == PitPhase.Requested && offset >= EntryStartMeters)
        {
            if (offset >= LaneStartMeters || !_stall.TryEnter(this))
            {
                Cancel();
                return null;
            }

            Phase = PitPhase.Entry;
        }
        if (Phase is PitPhase.Racing or PitPhase.Requested)
            return null;

        _managedTime += dt;
        if (_managedTime > MaximumManagedSeconds || offset >= MergeEndMeters)
        {
            Cancel();
            return null;
        }

        float speed = snapshot.SpeedMetersPerSecond;
        bool inLane = MathF.Abs(snapshot.TrackD - LaneOffsetMeters) <= LaneTolerance;
        bool inBox = offset >= ServiceBoxMeters - 2f && offset <= ServiceBoxMeters + 4f && inLane;

        if (Phase == PitPhase.Entry && offset >= LaneStartMeters)
            Phase = inLane && speed <= LaneSpeedLimitMetersPerSecond ? PitPhase.Lane : PitPhase.Exit;

        if (Phase == PitPhase.Lane && inBox && speed <= StationaryThreshold)
            Phase = PitPhase.Service;

        // A speeding car or one that overruns its stall rejoins without new tyres.
        if ((Phase is PitPhase.Lane or PitPhase.Service) &&
            (speed > LaneSpeedLimitMetersPerSecond || offset > ServiceBoxMeters + 4f))
            Phase = PitPhase.Exit;

        if (Phase == PitPhase.Service)
        {
            _stopTime = inBox && speed <= StationaryThreshold ? _stopTime + dt : 0f;
            if (_stopTime >= StopDurationSeconds)
            {
                RaceTires.Fit(car, _requestedCompound);
                Phase = PitPhase.Exit;
            }
        }

        float targetSpeed = Phase switch
        {
            PitPhase.Entry => ApproachSpeed(LaneTargetSpeed, LaneStartMeters - offset, 7f),
            PitPhase.Lane => MathF.Min(LaneTargetSpeed, ApproachSpeed(0f, ServiceBoxMeters - offset, 4f)),
            PitPhase.Service => 0f,
            PitPhase.Exit => LaneTargetSpeed + 8f * Blend(offset, MergeStartMeters, MergeEndMeters),
            _ => throw new InvalidOperationException($"Cannot control car in phase {Phase}."),
        };

        float lookahead = 8f + 0.5f * speed;
        TrackSample aimSample = track.Sample(snapshot.TrackS + lookahead);
        float aimOffset = offset + lookahead;
        float lane = LaneOffsetMeters * Blend(aimOffset, EntryStartMeters, LaneStartMeters) *
            (1f - Blend(aimOffset, MergeStartMeters, MergeEndMeters));
        Vector2 aim = aimSample.Center + lane * aimSample.Normal - snapshot.Position;
        float heading = snapshot.HeadingRadians;
        float left = -MathF.Sin(heading) * aim.X + MathF.Cos(heading) * aim.Y;
        float curvature = 2f * left / MathF.Max(aim.LengthSquared(), 1f);

        float accel = Phase == PitPhase.Service ? -4f : 3f * (targetSpeed - speed);
        float maximumBrake = snapshot.MaximumBrakeDecelerationMetersPerSecondSquared;
        return new DriverInput(snapshot.Steering.AngleFor(curvature), Math.Clamp(accel, -maximumBrake, 4f));
    }

    private static float ApproachSpeed(float speedAtTarget, float distance, float decel) =>
        MathF.Sqrt(speedAtTarget * speedAtTarget + 2f * decel * MathF.Max(distance, 0f));

    private static float Blend(float value, float start, float end)
    {
        float fraction = Math.Clamp((value - start) / (end - start), 0f, 1f);
        return fraction * fraction * (3f - 2f * fraction);
    }
}
