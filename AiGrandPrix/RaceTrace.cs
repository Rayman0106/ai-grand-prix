using System.Text.Json;
using System.Text.Json.Serialization;

namespace AiGrandPrix;

internal readonly record struct DriverDecision(DriveCommand Command, string? Failure = null, bool Retire = false);

internal sealed record RaceTraceHeader(int Version, string Track, int Laps, ulong Seed, int Cars,
    string? Vehicle = null, float[]?[]? BrakeBalancePlans = null, TireCompoundChoice[]? StartingCompounds = null)
{
    public const int LegacyVersion = 1;
    public const int FixedAeroVersion = 2;
    public const int RaceModesVersion = 3;
    public const int BrakeBalanceVersion = 4;
    public const int StartingCompoundsVersion = 5;
    public const int SoftWearCalibrationVersion = 6;
    public const int TrackLimitsReviewVersion = 7;
    public const int CurrentVersion = TrackLimitsReviewVersion;
    public const string CurrentTrack = "silverstone";

    [JsonIgnore]
    public bool IsSupported => Track == CurrentTrack && Laps is >= 1 and <= 25 && Cars is >= 1 and <= 12 &&
        (Version switch
        {
            LegacyVersion or FixedAeroVersion => Vehicle is null && BrakeBalancePlans is null && StartingCompounds is null,
            RaceModesVersion => Vehicle is null or "aero" && BrakeBalancePlans is null && StartingCompounds is null,
            BrakeBalanceVersion => HasBrakeBalancePlans && StartingCompounds is null,
            StartingCompoundsVersion or SoftWearCalibrationVersion or TrackLimitsReviewVersion => HasBrakeBalancePlans && StartingCompounds is { } compounds &&
                compounds.Length == Cars && compounds.All(compound => Enum.IsDefined(compound)),
            _ => false,
        });

    private bool HasBrakeBalancePlans => Vehicle is null or "aero" or "fixed" &&
        BrakeBalancePlans is { } plans && plans.Length == Cars && plans.All(SilverstoneBrakeBalance.IsValid);
}

internal sealed record RaceTraceTick(int Tick, DriverDecision[] Decisions);

internal static class RaceTrace
{
    internal static readonly JsonSerializerOptions Format = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.SnakeCaseLower,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        Converters = { new JsonStringEnumConverter(JsonNamingPolicy.SnakeCaseLower) },
    };

    public const string FileName = "commands.jsonl";
}

internal sealed class RaceTraceWriter : IDisposable
{
    private readonly StreamWriter _stream;

    public RaceTraceWriter(string outputDirectory, RaceTraceHeader header)
    {
        _stream = new StreamWriter(File.Open(Path.Combine(outputDirectory, RaceTrace.FileName), FileMode.CreateNew));
        _stream.WriteLine(JsonSerializer.Serialize(header, RaceTrace.Format));
    }

    public void Write(int tick, DriverDecision[] decisions) =>
        _stream.WriteLine(JsonSerializer.Serialize(new RaceTraceTick(tick, decisions), RaceTrace.Format));

    public void Dispose() => _stream.Dispose();
}

internal sealed class RaceTraceReader : IDisposable
{
    private readonly StreamReader _stream;

    public RaceTraceReader(string path)
    {
        _stream = File.OpenText(path);
        try
        {
            Header = Read<RaceTraceHeader>();
            if (!Header.IsSupported)
                throw new InvalidDataException("Unsupported race trace header.");
        }
        catch
        {
            _stream.Dispose();
            throw;
        }
    }

    public RaceTraceHeader Header { get; }

    public DriverDecision[] ReadTick(int tick)
    {
        RaceTraceTick record = Read<RaceTraceTick>();
        if (record.Tick != tick || record.Decisions is null || record.Decisions.Length != Header.Cars ||
            record.Decisions.Any(d => !d.Command.IsValid || (d.Retire && string.IsNullOrWhiteSpace(d.Failure))))
            throw new InvalidDataException($"Invalid decisions at tick {tick} in race trace.");
        return record.Decisions;
    }

    public void VerifyEnd()
    {
        if (_stream.ReadLine() is not null)
            throw new InvalidDataException("Race trace has extra ticks after race completion.");
    }

    private T Read<T>() where T : class
    {
        string line = _stream.ReadLine() ?? throw new InvalidDataException("Race trace ended before the race.");
        return JsonSerializer.Deserialize<T>(line, RaceTrace.Format)
            ?? throw new InvalidDataException("Null record in race trace.");
    }

    public void Dispose() => _stream.Dispose();
}
