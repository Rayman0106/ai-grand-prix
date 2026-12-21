using System.Globalization;
using Official.SingleTrack;
using StintegyEVO.Core.Racing;
using StintegyEVO.Core.Track;

namespace AiGrandPrix;

public readonly record struct StraightModeZone(float StartS, float EndS)
{
    public bool Contains(float s) => StartS < EndS ? s >= StartS && s < EndS : s >= StartS || s < EndS;
}

public readonly record struct RaceModesView(
    bool StraightMode, bool Overtake, bool PowerLimited, float RechargeRemainingJoules, float LapRechargeLimitJoules);

/// <summary>Dry 2026 British GP aid rules projected onto the local Silverstone circuit.</summary>
internal sealed class SilverstoneRaceModes(int carCount, bool energyRules)
{
    // FIA Doc 6 specifies the activation marks by corner. The endpoints here
    // are projected onto the local centreline and end before the next corner.
    internal static readonly IReadOnlyList<StraightModeZone> Zones = Array.AsReadOnly<StraightModeZone>(
        [new(5843f, 330f), new(1303f, 1870f), new(2440f, 2995f), new(4262f, 4850f)]);
    // FIA Doc 7, distances from the timing line and race-mode recharge limits.
    internal const float DetectionMeters = 5560f;
    internal const float ActivationMeters = 5631f;
    internal const float StandardRechargeJoules = 8_000_000f;
    internal const float OvertakeRechargeJoules = 8_500_000f;
    private const float DetectionGapSeconds = 1f;
    private readonly CarMode[] _cars = Enumerable.Range(0, carCount).Select(_ => new CarMode()).ToArray();
    private readonly List<Crossing> _detections = new(carCount);
    private double _previousTime;

    public void Observe(RaceFrameSnapshot frame, double time, Func<int, bool> racing, RaceCar[] cars, List<RaceEvent> events)
    {
        if (!energyRules)
            return;
        _detections.Clear();
        for (int i = 0; i < _cars.Length; i++)
        {
            RaceCarSnapshot snapshot = frame[i];
            CarMode state = _cars[i];
            state.OnTrack = racing(i) && snapshot.Region == TrackRegion.RacingSurface;
            if (state.OnTrack && state.PreviousOnTrack && state.PreviousDistance is { } previous &&
                Crossed(previous, snapshot.RaceDistanceMeters, snapshot.TrackLengthMeters, DetectionMeters,
                    out int cycle, out float fraction) && cycle > state.DetectionCycle)
            {
                _detections.Add(new Crossing(i, cycle, _previousTime + fraction * (time - _previousTime)));
            }
        }
        _detections.Sort(static (a, b) => a.Time.CompareTo(b.Time));
        foreach (Crossing crossing in _detections)
        {
            CarMode state = _cars[crossing.Index];
            double gap = double.PositiveInfinity;
            for (int other = 0; other < _cars.Length; other++)
            {
                double elapsed = crossing.Time - _cars[other].DetectionTime;
                if (other != crossing.Index && _cars[other].OnTrack && elapsed > 0)
                    gap = Math.Min(gap, elapsed);
            }
            state.DetectionTime = crossing.Time;
            state.DetectionCycle = crossing.Cycle;
            state.Qualified = gap < DetectionGapSeconds;
            if (state.Qualified)
                events.Add(new(crossing.Time, frame[crossing.Index].Id, "overtake_detected",
                    gap.ToString("F3", CultureInfo.InvariantCulture)));
        }
        for (int i = 0; i < _cars.Length; i++)
        {
            RaceCarSnapshot snapshot = frame[i];
            CarMode state = _cars[i];
            float current = snapshot.RaceDistanceMeters;
            if (state.PreviousDistance is { } previous)
            {
                if (state.OnTrack && state.PreviousOnTrack &&
                    Crossed(previous, current, snapshot.TrackLengthMeters, ActivationMeters, out int cycle, out _) &&
                    cycle > state.ActivationCycle)
                {
                    bool allowed = state.DetectionCycle == cycle && state.Qualified;
                    if (allowed != state.Overtake)
                        events.Add(new(time, snapshot.Id, allowed ? "overtake_activated" : "overtake_deactivated",
                            cycle.ToString(CultureInfo.InvariantCulture)));
                    state.Overtake = allowed;
                    state.ActivationCycle = cycle;
                }
                if (Crossed(previous, current, snapshot.TrackLengthMeters, 0f, out int lap, out _) &&
                    lap > state.RechargeLap)
                {
                    state.RechargeLap = lap;
                    state.RechargeLimit = state.Overtake ? OvertakeRechargeJoules : StandardRechargeJoules;
                    GrandPrixPowertrain.ResetLapRecharge(cars[i].State);
                }
            }
            state.PreviousDistance = current;
            state.PreviousOnTrack = state.OnTrack;
        }
        _previousTime = time;
    }

    // Use the unwrapped official progress so that a second crossing of a loop
    // after reversing cannot create a second grant for the same lap.
    private static bool Crossed(float previous, float current, float length, float offset,
        out int cycle, out float fraction)
    {
        cycle = (int)MathF.Floor((current - offset) / length);
        float gate = cycle * length + offset;
        if (cycle < 0 || previous >= gate || current <= previous)
        {
            fraction = 0f;
            return false;
        }
        fraction = (gate - previous) / (current - previous);
        return fraction <= 1f;
    }

    public RaceModesView View(int index, RaceCar car, RaceCarSnapshot snapshot)
    {
        CarMode state = _cars[index];
        // Power windows are fixed in lap-distance coordinates (Doc 7,
        // alternative C5.2.8 curve for the selected parts of Race/Sprint).
        float distance = snapshot.RaceDistanceMeters % snapshot.TrackLengthMeters;
        bool limited = energyRules && (distance is >= 350f and < 1000f or >= 4950f and < 5450f);
        return new(state.StraightMode, state.Overtake, limited,
            energyRules ? Math.Max(0f, state.RechargeLimit - GrandPrixPowertrain.LapRechargeJoules(car.State)) : 0f,
            energyRules ? state.RechargeLimit : 0f);
    }

    public void Apply(int index, RaceCar car, RaceCarSnapshot snapshot, TrackSample road, DriveCommand command, bool racing)
    {
        CarMode state = _cars[index];
        float speed = snapshot.SpeedMetersPerSecond;
        float lateral = MathF.Abs(snapshot.Steering.LateralDemand(road.Curvature));
        float grip = snapshot.Steering.FrontGripAccel + snapshot.Steering.RearGripAccel;
        state.StraightMode = racing && snapshot.Region == TrackRegion.RacingSurface && speed >= 25f &&
            command.Brake == 0f && command.Throttle > 0.08f && lateral < 0.55f * grip &&
            Zones.Any(zone => zone.Contains(snapshot.TrackS));
        RaceModesView view = View(index, car, snapshot);
        GrandPrixPowertrain.SetRaceControls(car.State, state.StraightMode, racing && view.Overtake, view.PowerLimited,
            energyRules && racing && command.Brake == 0f ? command.ErsHarvest : 0f, view.LapRechargeLimitJoules);
    }

    private readonly record struct Crossing(int Index, int Cycle, double Time);

    private sealed class CarMode
    {
        public float? PreviousDistance;
        public bool PreviousOnTrack;
        public bool OnTrack;
        public int DetectionCycle = -1;
        public double DetectionTime = double.NegativeInfinity;
        public bool Qualified;
        public int ActivationCycle = -1;
        public int RechargeLap = -1;
        public bool Overtake;
        public bool StraightMode;
        public float RechargeLimit = StandardRechargeJoules;
    }
}
