using System.Text.Json;
using System.Text.Json.Serialization;
using StintegyEVO.Core.Racing;

namespace AiGrandPrix;

internal sealed record RaceEvent(double TimeSeconds, string CarId, string Kind, string Detail);

internal sealed record Standing(string CarId, RaceScore Score, string? RetirementReason, bool Disqualified = false)
{
    public static Standing[] Classify(IEnumerable<Standing> entries) => entries
        .OrderBy(entry => entry.Disqualified)
        .ThenBy(entry => entry.Score.AdjustedFinishTimeSeconds ?? double.PositiveInfinity)
        .ThenByDescending(entry => entry.Score.CompletedLaps)
        .ThenByDescending(entry => entry.Score.RaceDistanceMeters)
        .ThenBy(entry => entry.CarId, StringComparer.Ordinal)
        .ToArray();
}

internal sealed record RaceSummary(int SchemaVersion, string Track, int Laps, ulong Seed, int ControlHertz,
    float BatteryCapacityJoules, Standing[] Standings, IReadOnlyList<RaceEvent> Events,
    IReadOnlyList<RaceIncident> Incidents, IReadOnlyList<CollisionIncident> CollisionIncidents,
    IReadOnlyList<CollisionRuling> CollisionRulings,
    [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] string? VehicleSpec = null,
    [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] TrackLimitsIncident[]? TrackLimitsIncidents = null,
    [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] TrackLimitsRuling[]? TrackLimitsRulings = null)
{
    public const int CurrentVersion = 3;

    public static readonly JsonSerializerOptions Json = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.SnakeCaseLower,
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter(JsonNamingPolicy.SnakeCaseLower, allowIntegerValues: false) },
    };

    public void Save(string directory)
    {
        Directory.CreateDirectory(directory);
        using var file = File.Open(Path.Combine(directory, "summary.json"), FileMode.CreateNew);
        JsonSerializer.Serialize(file, this, Json);
    }
}

internal sealed record CollisionIncident(int IncidentId, string FirstCarId, string SecondCarId,
    int FirstTick, int LastTick, bool FirstCarUnderEntrantControl, bool SecondCarUnderEntrantControl)
{
    public bool CanPenalize(string carId) => (FirstCarId == carId && FirstCarUnderEntrantControl) ||
        (SecondCarId == carId && SecondCarUnderEntrantControl);
}

internal sealed class CollisionLog
{
    private readonly List<CollisionIncident> _incidents = [];
    private readonly Dictionary<RaceContactPair, int> _lastIncident = [];

    public IReadOnlyList<CollisionIncident> Incidents => _incidents;

    public void Record(RaceContactPair pair, int tick, bool firstUnderEntrantControl, bool secondUnderEntrantControl)
    {
        // The solver can resolve the same contact in successive steps. Require
        // one second without contact before the same pair starts a new case.
        if (_lastIncident.TryGetValue(pair, out int index) &&
            tick - _incidents[index].LastTick <= GrandPrixRace.TickRate)
        {
            _incidents[index] = _incidents[index] with { LastTick = tick };
            return;
        }
        _lastIncident[pair] = _incidents.Count;
        _incidents.Add(new CollisionIncident(_incidents.Count + 1, pair.FirstCarId, pair.SecondCarId, tick, tick,
            firstUnderEntrantControl, secondUnderEntrantControl));
    }
}
