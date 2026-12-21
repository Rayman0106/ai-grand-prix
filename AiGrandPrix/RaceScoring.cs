using System.Numerics;
using StintegyEVO.Core.Racing;
using StintegyEVO.Core.Track;

namespace AiGrandPrix;

public readonly record struct RaceScore(
    int CompletedLaps,
    double RaceDistanceMeters,
    double? LastLapTimeSeconds,
    double? FinishTimeSeconds,
    double PenaltySeconds)
{
    public double? AdjustedFinishTimeSeconds => FinishTimeSeconds + PenaltySeconds;
}

public readonly record struct RaceIncident(string CarId, double TimeSeconds, string Kind, string Detail);

public sealed record TrackLimitsIncident(int IncidentId, string CarId, double StartTimeSeconds,
    double EndTimeSeconds, float StartTrackMeters, float EndTrackMeters, int CompletedLaps,
    float EntrySpeedMps, float ExitSpeedMps, float MaximumExcessMeters);

public sealed class RaceScoring
{
    private const float MaximumCheckpointSpacingMeters = 20f;
    private const double OffTrackGraceSeconds = 0.75;
    private const double OffTrackPenaltyRate = 2.0;
    private readonly TrackData _track;
    private readonly int _targetLaps;
    private readonly bool _reviewTrackLimits;
    private readonly TrackSample[] _checkpoints;
    private readonly TrackSample _finishLine;
    private readonly double _checkpointSpacing;
    private readonly Dictionary<RaceCar, Entry> _entries = [];
    private readonly List<RaceIncident> _events = [];
    private readonly List<TrackLimitsIncident> _trackLimitsIncidents = [];
    private int _nextTrackLimitsIncidentId;

    public RaceScoring(TrackData track, int targetLaps, bool reviewTrackLimits = false)
    {
        ArgumentNullException.ThrowIfNull(track);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(targetLaps);
        _track = track;
        _targetLaps = targetLaps;
        _reviewTrackLimits = reviewTrackLimits;
        _finishLine = track.Sample(track.StartingLineS);
        int sectors = Math.Max(2, (int)Math.Ceiling(track.LengthMeters / MaximumCheckpointSpacingMeters));
        _checkpointSpacing = track.LengthMeters / (double)sectors;
        _checkpoints = new TrackSample[sectors - 1];
        for (int i = 0; i < _checkpoints.Length; i++)
            _checkpoints[i] = track.Sample(track.StartingLineS + (float)((i + 1) * _checkpointSpacing));
    }

    public IReadOnlyList<RaceIncident> Events => _events;
    public IReadOnlyList<TrackLimitsIncident> TrackLimitsIncidents => _trackLimitsIncidents;

    public void Register(RaceCar car)
    {
        double startDistance = car.Progress.RaceDistanceMeters;
        _entries.Add(car, new Entry
        {
            PreviousPosition = car.State.Position,
            PreviousTrackMeters = car.Progress.CurrentS,
            PreviousSpeedMps = car.State.Speed,
            HasStartedLap = startDistance >= 0,
            Score = new RaceScore(0, startDistance, null, null, 0),
        });
    }

    public RaceScore GetStatus(RaceCar car) => _entries[car].Score;

    public void Observe(RaceCar car, double raceTimeSeconds, bool inPit = false)
    {
        Entry entry = _entries[car];
        if (entry.Score.FinishTimeSeconds.HasValue)
            return;

        Vector2 position = car.State.Position;
        float halfCarWidth = car.Collision.Body.WidthMeters * 0.5f;
        int previousLaps = entry.Score.CompletedLaps;
        if (entry.NextCheckpoint < _checkpoints.Length &&
            TryCross(entry.PreviousPosition, position, _checkpoints[entry.NextCheckpoint],
                halfCarWidth, allowRunoff: _reviewTrackLimits, out _, out _))
        {
            entry.HasStartedLap = true;
            entry.NextCheckpoint++;
            entry.DistanceAtCheckpoint = car.Progress.RaceDistanceMeters;
        }

        // Detect the finish across the physical corridor so a crossing in the
        // runoff resets an invalid attempt as well. Only the road counts for a lap.
        if (TryCross(entry.PreviousPosition, position, _finishLine, halfCarWidth,
                allowRunoff: true, out float fraction, out bool onRoad))
        {
            double time = entry.PreviousTime + fraction * (raceTimeSeconds - entry.PreviousTime);
            if (entry.HasStartedLap)
                CrossFinish(car, entry, time, onRoad);
            else
                entry.HasStartedLap = true;
            entry.NextCheckpoint = 0;
            entry.DistanceAtCheckpoint = car.Progress.RaceDistanceMeters;
        }

        RecordIncidents(car, entry, entry.Score.FinishTimeSeconds ?? raceTimeSeconds, inPit, halfCarWidth, previousLaps);
        double distanceFromGate = car.Progress.RaceDistanceMeters - entry.DistanceAtCheckpoint;
        double distanceThisLap = entry.HasStartedLap
            ? entry.NextCheckpoint * _checkpointSpacing + Math.Clamp(distanceFromGate, 0, _checkpointSpacing)
            : Math.Min(0, car.Progress.RaceDistanceMeters);
        entry.Score = entry.Score with
        {
            RaceDistanceMeters = entry.Score.CompletedLaps * (double)_track.LengthMeters + distanceThisLap,
        };
        entry.PreviousPosition = position;
        entry.PreviousTime = raceTimeSeconds;
        if (_reviewTrackLimits)
        {
            entry.PreviousTrackMeters = car.Progress.CurrentS;
            entry.PreviousSpeedMps = car.State.Speed;
        }
    }

    public void FinalizeTrackLimits(RaceCar car)
    {
        Entry entry = _entries[car];
        CloseTrackLimitsIncident(entry, entry.PreviousTime, entry.PreviousTrackMeters, entry.PreviousSpeedMps);
    }

    private void CrossFinish(RaceCar car, Entry entry, double time, bool onRoad)
    {
        if ((onRoad || _reviewTrackLimits) && entry.NextCheckpoint == _checkpoints.Length)
        {
            int completed = entry.Score.CompletedLaps + 1;
            entry.Score = entry.Score with
            {
                CompletedLaps = completed,
                LastLapTimeSeconds = time - entry.LapStartedAt,
                FinishTimeSeconds = completed == _targetLaps ? time : null,
            };
        }
        else
        {
            _events.Add(new RaceIncident(car.Id, time, "invalid_lap",
                $"Cleared {entry.NextCheckpoint} of {_checkpoints.Length} checkpoints, finish on road: {onRoad}."));
        }
        entry.LapStartedAt = time;
    }

    private void RecordIncidents(RaceCar car, Entry entry, double time, bool inPit, float halfCarWidth, int previousLaps)
    {
        bool wallContact = car.LastBoundaryContact.HasValue;
        if (wallContact && !entry.WallContact)
            _events.Add(new RaceIncident(car.Id, time, "wall_contact", "Car touched a track barrier."));
        entry.WallContact = wallContact;

        if (car.HitCarThisStep && !entry.CarContact)
            _events.Add(new RaceIncident(car.Id, time, "car_contact", "Upstream solver detected contact; fault unassigned."));
        entry.CarContact = car.HitCarThisStep;

        float excess = MathF.Abs(car.Progress.CurrentD) - (_track.Sample(car.Progress.CurrentS).HalfWidth + halfCarWidth);
        bool offTrack = !inPit && car.Progress.Region != TrackRegion.RacingSurface && excess > 0f;
        if (_reviewTrackLimits)
        {
            if (offTrack)
            {
                entry.TrackLimitsIncident ??= new TrackLimitsIncident(++_nextTrackLimitsIncidentId, car.Id,
                    entry.PreviousTime, time, entry.PreviousTrackMeters, car.Progress.CurrentS,
                    previousLaps, entry.PreviousSpeedMps, car.State.Speed, excess);
                var incident = entry.TrackLimitsIncident;
                float peak = MathF.Max(incident.MaximumExcessMeters, excess);
                if (peak != incident.MaximumExcessMeters)
                    entry.TrackLimitsIncident = incident with { MaximumExcessMeters = peak };
            }
            if (!offTrack || entry.Score.FinishTimeSeconds.HasValue)
                CloseTrackLimitsIncident(entry, time, car.Progress.CurrentS, car.State.Speed);
            return;
        }
        if (!offTrack)
        {
            entry.OffTrackStartedAt = null;
            return;
        }

        double offTrackStartedAt = entry.OffTrackStartedAt ??= entry.PreviousTime;
        double threshold = offTrackStartedAt + OffTrackGraceSeconds;
        if (time <= threshold)
            return;
        if (entry.PreviousTime <= threshold)
            _events.Add(new RaceIncident(car.Id, threshold, "off_track",
                $"Outside the racing surface past the grace period. Time penalty accrues at {OffTrackPenaltyRate:G} s/s."));
        entry.Score = entry.Score with
        {
            PenaltySeconds = entry.Score.PenaltySeconds + (time - Math.Max(threshold, entry.PreviousTime)) * OffTrackPenaltyRate,
        };
    }

    private void CloseTrackLimitsIncident(Entry entry, double time, float trackMeters, float speedMps)
    {
        if (entry.TrackLimitsIncident is not { } incident)
            return;
        _trackLimitsIncidents.Add(incident with { EndTimeSeconds = time, EndTrackMeters = trackMeters, ExitSpeedMps = speedMps });
        entry.TrackLimitsIncident = null;
    }

    private static bool TryCross(
        Vector2 previous, Vector2 position, TrackSample gate, float halfCarWidth,
        bool allowRunoff, out float fraction, out bool onRoad)
    {
        fraction = 0;
        onRoad = false;
        float before = Vector2.Dot(previous - gate.Center, gate.Tangent);
        float after = Vector2.Dot(position - gate.Center, gate.Tangent);
        if (before > 0 || after <= 0)
            return false;

        fraction = -before / (after - before);
        Vector2 crossing = Vector2.Lerp(previous, position, fraction);
        float lateral = Vector2.Dot(crossing - gate.Center, gate.Normal);
        onRoad = MathF.Abs(lateral) <= gate.HalfWidth + halfCarWidth;
        float buffer = lateral >= 0 ? gate.LeftBufferWidth : gate.RightBufferWidth;
        return onRoad || (allowRunoff && MathF.Abs(lateral) <= gate.HalfWidth + buffer + halfCarWidth);
    }

    private sealed class Entry
    {
        public RaceScore Score;
        public Vector2 PreviousPosition;
        public double PreviousTime;
        public int NextCheckpoint;
        public double DistanceAtCheckpoint;
        public bool HasStartedLap;
        public double LapStartedAt;
        public bool WallContact;
        public bool CarContact;
        public double? OffTrackStartedAt;
        public TrackLimitsIncident? TrackLimitsIncident;
        public float PreviousTrackMeters;
        public float PreviousSpeedMps;
    }
}
