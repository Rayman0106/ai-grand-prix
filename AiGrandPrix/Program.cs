using System.Globalization;
using System.Text.Json;
using AiGrandPrix;
using StintegyEVO.Core.Track;

#if PARTICIPANT_KIT
const string usage = """
    AI Grand Prix local participant simulator
      --driver <script.py>             Supply every driver in grid order (1–12)
      --laps 1..25 --seed 42 --output <new-directory>
      --python <executable> --timeout-ms <milliseconds>
      --benchmark-seconds <seconds>   Use a fixed simulated duration
      --no-telemetry --no-commands
      --replay <commands.jsonl>       Replay your own recorded run
    """;
#else
const string usage = """
    dotnet run --project AiGrandPrix -c Release -- [options]
      --controller builtin|python     Use built-in C# or the bundled Python pilots
      --cars 1..12 --laps 1..25 --seed 42 --output <new-directory>
      --python <executable> --timeout-ms <milliseconds>
      --driver <script.py>            Trusted local driver, repeat in grid order
      --vehicle fixed|aero|silverstone  Compare fixed aero, active aero, or full 2026 Silverstone rules
      --fault timeout|crash|invalid|nonfinite [--fault-tick <tick>]
      --replay <commands.jsonl>        Read seed, cars and laps from the trace
      --review <summary.json> [--verdicts <collisions.json>] [--track-verdicts <track-limits.json>] --output <new-directory>
      --benchmark-seconds <seconds> [--no-telemetry]
    """;
#endif

if (args is ["--help"])
{
    Console.WriteLine(usage);
    return 0;
}

int laps = 2;
int? cars = null;
ulong seed = 42;
string controller = "builtin";
string vehicle = "silverstone";
string python = "python";
int timeoutMs = 100;
string? fault = null;
int faultTick = 120;
string? replayPath = null;
string? reviewPath = null;
string? verdictPath = null;
string? trackVerdictPath = null;
int? benchmarkSeconds = null;
bool writeTelemetry = true;
#if PARTICIPANT_KIT
bool writeCommands = true;
#endif
string output = Path.Combine(Environment.CurrentDirectory, "race-results");
var scripts = new List<string>();
var specified = new HashSet<string>(StringComparer.Ordinal);
for (int i = 0; i < args.Length; i++)
{
    string flag = args[i];
    if (!specified.Add(flag) && flag != "--driver")
        return UsageError();
    if (flag == "--no-telemetry")
    {
        writeTelemetry = false;
        continue;
    }
#if PARTICIPANT_KIT
    if (flag == "--no-commands")
    {
        writeCommands = false;
        continue;
    }
#endif
    if (++i == args.Length)
        return UsageError();
    string value = args[i];
    switch (flag)
    {
        case "--laps" when TryInt(value, 1, 25, out int parsedLaps):
            laps = parsedLaps;
            break;
        case "--cars" when TryInt(value, 1, 12, out int parsedCars):
            cars = parsedCars;
            break;
        case "--seed" when ulong.TryParse(value, NumberStyles.None, CultureInfo.InvariantCulture, out ulong parsedSeed):
            seed = parsedSeed;
            break;
        case "--output" when !string.IsNullOrWhiteSpace(value):
            output = Path.GetFullPath(value);
            break;
        case "--controller" when value is "builtin" or "python":
            controller = value;
            break;
        case "--vehicle" when value is "fixed" or "aero" or "silverstone":
            vehicle = value;
            break;
        case "--python" when !string.IsNullOrWhiteSpace(value):
            python = value;
            break;
        case "--driver" when File.Exists(value):
            scripts.Add(Path.GetFullPath(value));
            break;
        case "--timeout-ms" when TryInt(value, 10, 5000, out int parsedTimeout):
            timeoutMs = parsedTimeout;
            break;
        case "--fault" when value is "timeout" or "crash" or "invalid" or "nonfinite":
            fault = value;
            break;
        case "--fault-tick" when TryInt(value, 0, int.MaxValue, out int parsedTick):
            faultTick = parsedTick;
            break;
        case "--replay" when File.Exists(value):
            replayPath = Path.GetFullPath(value);
            break;
        case "--review" when File.Exists(value):
            reviewPath = Path.GetFullPath(value);
            break;
        case "--verdicts" when File.Exists(value):
            verdictPath = Path.GetFullPath(value);
            break;
        case "--track-verdicts" when File.Exists(value):
            trackVerdictPath = Path.GetFullPath(value);
            break;
        case "--benchmark-seconds" when TryInt(value, 1, 600, out int parsedDuration):
            benchmarkSeconds = parsedDuration;
            break;
        default:
            return UsageError();
    }
}

#if PARTICIPANT_KIT
if (replayPath is null && (scripts.Count == 0 ||
        specified.Any(flag => flag is not ("--driver" or "--laps" or "--seed" or "--output"
            or "--python" or "--timeout-ms" or "--benchmark-seconds" or "--no-telemetry" or "--no-commands"))))
    return UsageError();
#endif
if (replayPath is not null && specified.Any(flag => flag is not ("--replay" or "--output" or "--no-telemetry")))
    return UsageError();
if ((reviewPath is null) != (verdictPath is null && trackVerdictPath is null) ||
    (reviewPath is not null && specified.Any(flag => flag is not ("--review" or "--verdicts" or "--track-verdicts" or "--output"))))
    return UsageError();
if ((scripts.Count > 0 && (fault is not null || cars.HasValue && cars.Value != scripts.Count || scripts.Count > 12)) ||
    (fault is null && specified.Contains("--fault-tick")))
    return UsageError();
if (new[] { "summary.json", "telemetry.csv", RaceTrace.FileName }.Any(file => File.Exists(Path.Combine(output, file))))
{
    Console.Error.WriteLine($"Race output already exists in {output}. Choose a new output directory.");
    return 1;
}

var workers = new List<PythonDriver>();
try
{
    if (reviewPath is not null)
    {
        RaceSummary reviewed = RaceStewards.Review(reviewPath, verdictPath, trackVerdictPath);
        reviewed.Save(output);
        PrintStandings(reviewed.Standings);
        Console.WriteLine(output);
        return 0;
    }
    using RaceTraceReader? replay = replayPath is null ? null : new RaceTraceReader(replayPath);
    int driverCount = replay?.Header.Cars ?? cars ?? (scripts.Count == 0 ? 2 : scripts.Count);
    laps = replay?.Header.Laps ?? laps;
    seed = replay?.Header.Seed ?? seed;
    string circuitPath = Path.Combine(AppContext.BaseDirectory, "silverstone");
    CircuitManifest circuit = CircuitManifest.Parse(File.ReadAllText(Path.Combine(circuitPath, CircuitManifest.FileName)));
    TrackData track = CircuitTrackFile.Parse(circuit, File.ReadAllText(Path.Combine(circuitPath, circuit.Track)));
    var drivers = new IGrandPrixDriver?[driverCount];
    if (replay is null)
    {
#if PARTICIPANT_KIT
        for (int i = 0; i < drivers.Length; i++)
        {
            var worker = new PythonDriver(python, scripts[i], TimeSpan.FromMilliseconds(timeoutMs));
            workers.Add(worker);
            drivers[i] = worker;
        }
#else
        bool usePython = controller == "python" || scripts.Count > 0 || fault is not null;
        for (int i = 0; i < drivers.Length; i++)
        {
            if (!usePython)
            {
                drivers[i] = new BaselineDriver(makesPitStop: i == 0, topSpeed: 72f, deploy: i == 0 ? 0.8f : 0.25f);
                continue;
            }
            var arguments = new List<string>();
            string script = Path.Combine(AppContext.BaseDirectory, "python", "baseline.py");
            if (scripts.Count > 0)
                script = scripts[i];
            else if (i == 0 && fault is not null)
            {
                script = Path.Combine(AppContext.BaseDirectory, "python", "fault_fixture.py");
                arguments.AddRange(["--mode", fault, "--at-tick", faultTick.ToString(CultureInfo.InvariantCulture)]);
            }
            var worker = new PythonDriver(python, script, TimeSpan.FromMilliseconds(timeoutMs), arguments.ToArray());
            workers.Add(worker);
            drivers[i] = worker;
        }
#endif
    }

    int version = replay?.Header.Version ?? RaceTraceHeader.CurrentVersion;
    string? traceVehicle = replay is null ? (vehicle == "silverstone" ? null : vehicle) : replay.Header.Vehicle;
    var race = new GrandPrixRace(track, laps, seed, drivers, version, traceVehicle);
#if PARTICIPANT_KIT
    RaceRun run = await race.RunAsync(output, writeTelemetry, benchmarkSeconds, replay, writeCommands);
#else
    RaceRun run = await race.RunAsync(output, writeTelemetry, benchmarkSeconds, replay);
#endif
    Console.WriteLine($"Silverstone · {laps} lap(s) · seed {seed}");
    PrintStandings(run.Standings);
    double simSeconds = run.Ticks / (double)GrandPrixRace.TickRate;
    double wallSeconds = run.WallClock.TotalSeconds;
    Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
        $"{run.Ticks} ticks · {simSeconds:F3} s simulated · {wallSeconds:F3} s wall · {simSeconds / wallSeconds:F2}x real time"));
    if (benchmarkSeconds.HasValue)
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"Core Step: {run.PhysicsTime.TotalSeconds:F6} s · {simSeconds / run.PhysicsTime.TotalSeconds:F2}x real time"));
    Console.WriteLine(output);
    if (benchmarkSeconds.HasValue)
        return run.Standings.Any(entry => entry.RetirementReason is not null) ? 2 : 0;
    return run.Standings.All(entry => entry.Score.FinishTimeSeconds.HasValue) ? 0 : 2;
}
catch (Exception error) when (error is IOException or UnauthorizedAccessException or JsonException or InvalidDataException)
{
    Console.Error.WriteLine(error.Message);
    return 1;
}
finally
{
    await Task.WhenAll(workers.Select(worker => worker.DisposeAsync().AsTask()));
}

int UsageError()
{
    Console.Error.WriteLine(usage);
    return 1;
}

static bool TryInt(string value, int min, int max, out int result) =>
    int.TryParse(value, NumberStyles.None, CultureInfo.InvariantCulture, out result) && result >= min && result <= max;

static void PrintStandings(Standing[] standings)
{
    for (int i = 0; i < standings.Length; i++)
    {
        Standing entry = standings[i];
        if (entry.Disqualified)
        {
            Console.WriteLine($"DSQ {entry.CarId}");
            continue;
        }
        string finish = entry.Score.AdjustedFinishTimeSeconds is { } seconds
            ? string.Create(CultureInfo.InvariantCulture, $"{seconds:F3} s")
            : $"DNF ({entry.Score.CompletedLaps} laps{(entry.RetirementReason is { } reason ? $", {reason}" : "")})";
        Console.WriteLine($"{i + 1}. {entry.CarId}  {finish}");
    }
}
