using System.Text.Json;
using System.Text.Json.Serialization;

namespace AiGrandPrix;

internal enum CollisionFinding
{
    Unspecified,
    Intentional,
    LossOfControl,
    RacingIncident,
}

internal sealed record StewardVerdict(int IncidentId, string CarId, CollisionFinding Finding, string Reason, double? PenaltySeconds);

internal sealed record CollisionRuling(int IncidentId, string CarId, CollisionFinding Finding, string Reason,
    double PenaltySeconds, bool Disqualified);

internal enum TrackLimitsFinding
{
    Unspecified,
    Strike,
    LossOfControlNoAdvantage,
    ForcedOffNoAdvantage,
    AvoidedCollisionNoAdvantage,
}

internal sealed record TrackLimitsVerdict(int IncidentId, string CarId, TrackLimitsFinding Finding, string Reason);
internal sealed record TrackLimitsRuling(int IncidentId, string CarId, TrackLimitsFinding Finding, string Reason,
    int StrikeCount, double PenaltySeconds);

internal static class RaceStewards
{
    private const double FirstIntentionalCollisionPenaltySeconds = 10;
    private const int TrackLimitsWarnings = 3;
    private const double TrackLimitsPenaltySeconds = 5;
    private static readonly JsonSerializerOptions VerdictJson = new(RaceSummary.Json)
    {
        UnmappedMemberHandling = JsonUnmappedMemberHandling.Disallow,
    };

    public static RaceSummary Review(string summaryPath, string? verdictPath, string? trackVerdictPath = null)
    {
        using var summaryStream = File.OpenRead(summaryPath);
        var summary = JsonSerializer.Deserialize<RaceSummary>(summaryStream, RaceSummary.Json);
        if (summary is null || summary.SchemaVersion != RaceSummary.CurrentVersion || summary.CollisionIncidents is null ||
            summary.CollisionRulings is null || summary.Standings is null)
            throw new InvalidDataException("Review requires an original race summary with a collision log.");
        if (summary.CollisionRulings.Count > 0 || summary.TrackLimitsRulings is not null)
            throw new InvalidDataException("Use the original race summary when issuing or updating verdicts.");

        if (verdictPath is null && trackVerdictPath is null)
            throw new InvalidDataException("Provide at least one steward verdict file.");
        var verdicts = verdictPath is null ? [] : ReadVerdicts<StewardVerdict>(verdictPath);

        var incidents = summary.CollisionIncidents.ToDictionary(incident => incident.IncidentId);
        var standings = summary.Standings.ToDictionary(standing => standing.CarId, StringComparer.Ordinal);
        var seen = new HashSet<(int IncidentId, string CarId)>();
        var verified = new List<StewardVerdict>(verdicts.Length);
        foreach (StewardVerdict? verdict in verdicts)
        {
            if (verdict is null || string.IsNullOrWhiteSpace(verdict.CarId) || string.IsNullOrWhiteSpace(verdict.Reason) ||
                !standings.ContainsKey(verdict.CarId) || !incidents.TryGetValue(verdict.IncidentId, out var incident) ||
                !incident.CanPenalize(verdict.CarId))
                throw new InvalidDataException("Each verdict must name a logged collision, an eligible involved car and a reason.");
            if (!seen.Add((verdict.IncidentId, verdict.CarId)))
                throw new InvalidDataException($"Duplicate verdict for incident {verdict.IncidentId}, {verdict.CarId}.");
            if (verdict.Finding == CollisionFinding.Unspecified ||
                (verdict.Finding != CollisionFinding.LossOfControl && verdict.PenaltySeconds.HasValue) ||
                (verdict.PenaltySeconds is { } penalty && (!double.IsFinite(penalty) || penalty < 0)))
                throw new InvalidDataException("Only a loss-of-control finding can specify a non-negative discretionary time penalty.");
            verified.Add(verdict);
        }

        var previousIntentionalEnd = new Dictionary<string, int>(StringComparer.Ordinal);
        var rulings = new List<CollisionRuling>(verified.Count);
        foreach (StewardVerdict verdict in verified.OrderBy(v => v.IncidentId).ThenBy(v => v.CarId, StringComparer.Ordinal))
        {
            Standing standing = standings[verdict.CarId];
            double seconds = 0;
            bool disqualified = false;
            if (!standing.Disqualified)
            {
                if (verdict.Finding == CollisionFinding.Intentional)
                {
                    CollisionIncident incident = incidents[verdict.IncidentId];
                    if (!previousIntentionalEnd.TryGetValue(verdict.CarId, out int previousEnd))
                        seconds = FirstIntentionalCollisionPenaltySeconds;
                    else if (incident.FirstTick <= previousEnd)
                        throw new InvalidDataException($"Overlapping contacts for {verdict.CarId} need one intentional-collision verdict.");
                    else
                        disqualified = true;
                    previousIntentionalEnd[verdict.CarId] = incident.LastTick;
                }
                else if (verdict.Finding == CollisionFinding.LossOfControl)
                    seconds = verdict.PenaltySeconds ?? 0;
            }

            double totalSeconds = standing.Score.PenaltySeconds + seconds;
            if (!double.IsFinite(totalSeconds) || !double.IsFinite((standing.Score.FinishTimeSeconds ?? 0) + totalSeconds))
                throw new InvalidDataException("Total time penalty is out of range.");
            standings[verdict.CarId] = standing with
            {
                Score = standing.Score with { PenaltySeconds = totalSeconds },
                Disqualified = standing.Disqualified || disqualified,
            };
            rulings.Add(new CollisionRuling(verdict.IncidentId, verdict.CarId, verdict.Finding, verdict.Reason, seconds, disqualified));
        }

        TrackLimitsRuling[]? trackRulings = trackVerdictPath is null
            ? null : ReviewTrackLimits(summary.TrackLimitsIncidents, trackVerdictPath, standings);
        return summary with { Standings = Standing.Classify(standings.Values), CollisionRulings = rulings, TrackLimitsRulings = trackRulings };
    }

    private static T[] ReadVerdicts<T>(string path) where T : class
    {
        using var stream = File.OpenRead(path);
        var verdicts = JsonSerializer.Deserialize<T[]>(stream, VerdictJson);
        if (verdicts is null || verdicts.Length == 0)
            throw new InvalidDataException("Provide at least one steward verdict.");
        return verdicts;
    }

    private static TrackLimitsRuling[] ReviewTrackLimits(TrackLimitsIncident[]? incidents, string path,
        Dictionary<string, Standing> standings)
    {
        if (incidents is null)
            throw new InvalidDataException("This race did not record track limits cases for review.");
        var verdicts = ReadVerdicts<TrackLimitsVerdict>(path);
        var byId = incidents.ToDictionary(incident => incident.IncidentId);
        var seen = new HashSet<int>();
        foreach (var verdict in verdicts)
        {
            if (verdict is null || string.IsNullOrWhiteSpace(verdict.CarId) || string.IsNullOrWhiteSpace(verdict.Reason) ||
                !byId.TryGetValue(verdict.IncidentId, out var incident) || incident.CarId != verdict.CarId ||
                !standings.ContainsKey(verdict.CarId) || verdict.Finding == TrackLimitsFinding.Unspecified || !seen.Add(verdict.IncidentId))
                throw new InvalidDataException("Each track limits verdict must name a distinct logged case, its driver, a finding and a reason.");
        }

        var strikes = new Dictionary<string, int>(StringComparer.Ordinal);
        var rulings = new List<TrackLimitsRuling>(verdicts.Length);
        foreach (var verdict in verdicts.OrderBy(item => byId[item.IncidentId].StartTimeSeconds).ThenBy(item => item.IncidentId))
        {
            Standing standing = standings[verdict.CarId];
            int count = strikes.GetValueOrDefault(verdict.CarId);
            double seconds = 0;
            if (verdict.Finding == TrackLimitsFinding.Strike)
            {
                strikes[verdict.CarId] = ++count;
                if (count > TrackLimitsWarnings)
                    seconds = TrackLimitsPenaltySeconds;
                standings[verdict.CarId] = standing with { Score = standing.Score with { PenaltySeconds = standing.Score.PenaltySeconds + seconds } };
            }
            rulings.Add(new TrackLimitsRuling(verdict.IncidentId, verdict.CarId, verdict.Finding, verdict.Reason, count, seconds));
        }
        return rulings.ToArray();
    }
}
