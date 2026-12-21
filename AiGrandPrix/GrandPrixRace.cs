using System.Collections.Immutable;
using System.Diagnostics;
using System.Globalization;
using Official.FormulaAMixed;
using Official.SingleTrack;
using StintegyEVO.Core.Cars;
using StintegyEVO.Core.Racing;
using StintegyEVO.Core.Track;

namespace AiGrandPrix;

internal sealed class GrandPrixRace
{
    public const int TickRate = 60;
    private const float DeltaSeconds = 1f / TickRate;
    private const int TelemetryTickInterval = 6;
    private readonly CircuitView _trackView;
    private readonly RaceSimulation _simulation;
    private readonly RaceScoring _scoring;
    private readonly RaceEntry[] _entries;
    private readonly Dictionary<string, RaceEntry> _entriesById;
    private readonly CollisionLog _collisions = new();
#if !PARTICIPANT_KIT
    private readonly BaselineDriver _cooldownDriver = new(makesPitStop: false, topSpeed: 55f, deploy: 0f);
#endif
    private readonly List<RaceEvent> _events = [];
    private readonly int _laps;
    private readonly ulong _seed;
    private readonly int _physicsVersion;
    private readonly bool _reviewTrackLimits;
    private readonly string? _vehicle;
    private readonly SilverstoneRaceModes? _raceModes;
    private readonly RaceCar[] _cars;

    public GrandPrixRace(TrackData track, int laps, ulong seed, IReadOnlyList<IGrandPrixDriver?> drivers,
        int physicsVersion, string? vehicle)
    {
        if (drivers.Count < 1 || drivers.Count > Math.Min(12, track.StartingGridCount))
            throw new ArgumentOutOfRangeException(nameof(drivers));

        _physicsVersion = physicsVersion;
        _reviewTrackLimits = physicsVersion >= RaceTraceHeader.TrackLimitsReviewVersion && laps >= 3;
        _vehicle = vehicle;
        _raceModes = physicsVersion >= RaceTraceHeader.RaceModesVersion && vehicle != "fixed"
            ? new SilverstoneRaceModes(drivers.Count, vehicle != "aero") : null;
        _trackView = new CircuitView(track, _raceModes is null ? null : SilverstoneRaceModes.Zones,
            physicsVersion >= RaceTraceHeader.BrakeBalanceVersion ? SilverstoneBrakeBalance.Zones : null);
        _simulation = new RaceSimulation(track, seed: seed);
        _scoring = new RaceScoring(track, laps, _reviewTrackLimits);
        _laps = laps;
        _seed = seed;
        bool useLegacyPhysics = physicsVersion == RaceTraceHeader.LegacyVersion;
        float softWearScale = physicsVersion >= RaceTraceHeader.SoftWearCalibrationVersion ? 1.65f : 1.35f;
        var model = FormulaAMixedCar.BuildGrandPrix([
            Compound("medium", useLegacyPhysics ? 2.40f : 2.05f, 1f, 1f),
            Compound("soft", useLegacyPhysics ? 2.51f : 2.15f, softWearScale, 1.07f),
            Compound("hard", useLegacyPhysics ? 2.31f : 1.96f, 0.75f, 0.95f),
        ], useLegacyPhysics, historicalBrakeAndGripAssists: _trackView.BrakeBalanceZones is null);
        var pitStall = new PitStall();
        _entries = new RaceEntry[drivers.Count];
        _cars = new RaceCar[drivers.Count];
        for (int i = 0; i < _entries.Length; i++)
        {
            Grid grid = track.Grids[i + 1];
            var state = new CarState { Position = grid.Position, Heading = track.Sample(grid.S).Heading };
            var car = new RaceCar($"car-{i + 1:00}", model, state: state);
            _simulation.AddCar(car);
            _scoring.Register(car);
            _cars[i] = car;
            _entries[i] = new RaceEntry(car, drivers[i], new PitService(track, pitStall));
        }
        _entriesById = _entries.ToDictionary(entry => entry.Car.Id, StringComparer.Ordinal);
    }

    public async Task<RaceRun> RunAsync(string outputDirectory, bool writeTelemetry, int? benchmarkSeconds,
        RaceTraceReader? replay, bool writeCommands = true)
    {
        Directory.CreateDirectory(outputDirectory);
        using var telemetry = writeTelemetry ? new StreamWriter(File.Open(Path.Combine(outputDirectory, "telemetry.csv"), FileMode.CreateNew)) : null;
        const string telemetryHeader = "tick,time_s,car,x_m,y_m,heading_rad,speed_mps,track_s_m,track_d_m,completed_laps,pit_phase,compound,battery_fraction,ers_draw_kw,ers_recovery_kw,wake_velocity_deficit_fraction,wake_downforce_loss,wear_fl,wear_fr,wear_rl,wear_rr,temp_fl_c,temp_fr_c,temp_rl_c,temp_rr_c";
        telemetry?.WriteLine(telemetryHeader +
            (_raceModes is null ? "" : ",straight_mode,overtake,power_limited,lap_recharge_j,lap_recharge_limit_j") +
            (_trackView.BrakeBalanceZones is null ? "" : ",front_brake_share"));
        ICar model = _entries[0].Car.Car;
        string[] channels = model.TelemetryChannels.Select(channel => channel.Id).ToArray();
        int ersDrawIndex = Array.IndexOf(channels, "drive_power_kw");
        int ersRecoveryIndex = Array.IndexOf(channels, "regen_power_kw");
        var instruments = new float[channels.Length];

        if (replay is null)
            await Task.WhenAll(_entries.Select(StartDriverAsync));
        TireCompoundChoice[]? startingCompounds = replay is null
            ? _entries.Select(entry => (entry.Driver as PythonDriver)?.StartingCompound ?? TireCompoundChoice.Medium).ToArray()
            : replay.Header.StartingCompounds;
        if (startingCompounds is not null)
        {
            for (int i = 0; i < _entries.Length; i++)
                if (startingCompounds[i] != TireCompoundChoice.Medium)
                    RaceTires.Fit(_entries[i].Car, startingCompounds[i]);
        }
        float[]?[]? brakePlans = null;
        if (_trackView.BrakeBalanceZones is not null)
        {
            brakePlans = replay?.Header.BrakeBalancePlans ??
                _entries.Select(entry => (entry.Driver as PythonDriver)?.BrakeBalancePlan).ToArray();
            for (int i = 0; i < _entries.Length; i++)
                _entries[i].BrakeBalance = new SilverstoneBrakeBalance(brakePlans[i]);
        }
        using var trace = !writeCommands || benchmarkSeconds.HasValue || replay is not null ? null
            : new RaceTraceWriter(outputDirectory, new RaceTraceHeader(_physicsVersion,
                RaceTraceHeader.CurrentTrack, _laps, _seed, _entries.Length, _vehicle, brakePlans, startingCompounds));
        var requests = new Task<DriverDecision>[_entries.Length];
        var decisions = new DriverDecision[_entries.Length];
        int maxTicks = checked((benchmarkSeconds ?? (_laps + 1) * 360) * TickRate);
        int tick = 0;
        long physicsCounterTicks = 0;
        Func<int, bool> entrantRacing = index => UnderEntrantControl(_entries[index]);
        var wallClock = Stopwatch.StartNew();
        for (; tick <= maxTicks; tick++)
        {
            double time = tick / (double)TickRate;
            RaceFrameSnapshot frame = _simulation.CaptureFrame();
            _raceModes?.Observe(frame, time, entrantRacing, _cars, _events);
            bool raceEnded = !benchmarkSeconds.HasValue && _entries.All(entry => entry.Retired || Finished(entry));
            if (telemetry is not null && (tick % TelemetryTickInterval == 0 || raceEnded || tick == maxTicks))
            {
                for (int i = 0; i < _entries.Length; i++)
                {
                    RaceEntry entry = _entries[i];
                    model.ReadTelemetry(entry.Car.State, instruments);
                    WriteTelemetry(telemetry, tick, time, frame[i], entry.Pit.Phase,
                        _scoring.GetStatus(entry.Car).CompletedLaps, instruments[ersDrawIndex], instruments[ersRecoveryIndex],
                        _raceModes?.View(i, entry.Car, frame[i]), entry.BrakeBalance?.FrontShare);
                }
            }
            if (raceEnded || tick == maxTicks)
                break;

            if (replay is not null)
                decisions = replay.ReadTick(tick);
            else
            {
                var world = CapturePublicCars(frame);
                for (int i = 0; i < _entries.Length; i++)
                {
                    RaceEntry entry = _entries[i];
                    var observation = new RaceObservation(tick, time, DeltaSeconds, frame[i],
                        _scoring.GetStatus(entry.Car).CompletedLaps, entry.Pit.Phase, _trackView, world,
                        _raceModes?.View(i, entry.Car, frame[i]), _laps, entry.BrakeBalance?.HeldFrontShare);
                    requests[i] = ReadCommandAsync(entry, observation);
                }
                for (int i = 0; i < _entries.Length; i++)
                    decisions[i] = await requests[i];
                trace?.Write(tick, decisions);
            }
            for (int i = 0; i < _entries.Length; i++)
                if (_entries[i].Car.IsActiveInRace)
                    ApplyDecision(i, _entries[i], frame[i], decisions[i], time);

            long stepStarted = Stopwatch.GetTimestamp();
            _simulation.Step(DeltaSeconds);
            physicsCounterTicks += Stopwatch.GetTimestamp() - stepStarted;
            for (int i = 0; i < _simulation.ContactsThisStep.Count; i++)
            {
                RaceContactPair pair = _simulation.ContactsThisStep[i];
                _collisions.Record(pair, tick + 1, UnderEntrantControl(_entriesById[pair.FirstCarId]),
                    UnderEntrantControl(_entriesById[pair.SecondCarId]));
            }
            double nextTime = (tick + 1) / (double)TickRate;
            foreach (RaceEntry entry in _entries)
            {
                if (entry.Retired || !entry.Car.IsActiveInRace)
                    continue;
                _scoring.Observe(entry.Car, nextTime, IsPitManaged(entry));
                if (_reviewTrackLimits && Finished(entry))
                {
                    entry.Pit.Cancel();
                    entry.Car.IsActiveInRace = false;
                }
            }
        }
        telemetry?.Flush();
        wallClock.Stop();
        replay?.VerifyEnd();

        if (_reviewTrackLimits)
            foreach (RaceEntry entry in _entries)
                _scoring.FinalizeTrackLimits(entry.Car);
        Standing[] standings = Standing.Classify(_entries.Select(entry =>
            new Standing(entry.Car.Id, _scoring.GetStatus(entry.Car), entry.RetirementReason)));
        var summary = new RaceSummary(RaceSummary.CurrentVersion, RaceTraceHeader.CurrentTrack, _laps, _seed, TickRate,
            GrandPrixPowertrain.BatteryCapacityJoules, standings, _events, _scoring.Events, _collisions.Incidents, [],
            _physicsVersion switch
            {
                RaceTraceHeader.LegacyVersion => null,
                RaceTraceHeader.FixedAeroVersion => "f1_2026",
                _ => _vehicle switch
                {
                    "fixed" => "f1_2026",
                    "aero" => "f1_2026_straight_mode",
                    _ => "f1_2026_silverstone",
                }
            }, _reviewTrackLimits ? _scoring.TrackLimitsIncidents.OrderBy(incident => incident.IncidentId).ToArray() : null);
        summary.Save(outputDirectory);
        return new RaceRun(standings, tick, wallClock.Elapsed,
            TimeSpan.FromSeconds(physicsCounterTicks / (double)Stopwatch.Frequency));
    }

    private bool Finished(RaceEntry entry) => _scoring.GetStatus(entry.Car).FinishTimeSeconds.HasValue;

    private bool UnderEntrantControl(RaceEntry entry) =>
        !entry.Retired && !Finished(entry) && !entry.InFallback && !IsPitManaged(entry);

    private static bool IsPitManaged(RaceEntry entry) =>
        entry.Pit.Phase is PitPhase.Entry or PitPhase.Lane or PitPhase.Service or PitPhase.Exit;

    private ImmutableArray<PublicCar> CapturePublicCars(RaceFrameSnapshot frame)
    {
        var publicCars = ImmutableArray.CreateBuilder<PublicCar>(_entries.Length);
        for (int i = 0; i < _entries.Length; i++)
        {
            if (!_entries[i].Car.IsActiveInRace)
                continue;
            RaceCarSnapshot car = frame[i];
            publicCars.Add(new PublicCar(car.Id, car.Position, car.Velocity, car.HeadingRadians,
                car.SpeedMetersPerSecond, car.TrackS, car.TrackD, car.RaceDistanceMeters, _entries[i].Pit.Phase));
        }
        return publicCars.ToImmutable();
    }

    private async Task StartDriverAsync(RaceEntry entry)
    {
        if (entry.Driver is not PythonDriver worker)
            return;
        try { await worker.StartAsync(_trackView, entry.Car.Id); }
        catch (PythonDriverException error) { entry.StartFailure = error.Reason; }
    }

    private async Task<DriverDecision> ReadCommandAsync(RaceEntry entry, RaceObservation observation)
    {
        if (!entry.Car.IsActiveInRace)
            return new DriverDecision(new DriveCommand(0f, 0f, 0.25f));
        if (entry.Retired || Finished(entry))
#if PARTICIPANT_KIT
            return new DriverDecision(new DriveCommand(0f, 0f, 0.25f));
#else
            return new DriverDecision(_cooldownDriver.Drive(in observation));
#endif
        var fallback = new DriveCommand(0f, 0f, 0.25f);
        if (entry.StartFailure is { } startup)
            return new DriverDecision(fallback, startup, Retire: true);
        try
        {
            DriveCommand command = entry.Driver is PythonDriver worker
                ? await worker.RequestCommandAsync(observation)
                : entry.Driver!.Drive(in observation);
            return command.IsValid ? new DriverDecision(command) : new DriverDecision(fallback, "invalid_command");
        }
        catch (PythonDriverException error)
        {
            return new DriverDecision(fallback, error.Reason, Retire: error.IsTerminal);
        }
        catch (Exception exception) when (exception is not OutOfMemoryException)
        {
            return new DriverDecision(fallback, exception.GetType().Name);
        }
    }

    private void ApplyDecision(int index, RaceEntry entry, RaceCarSnapshot snapshot, DriverDecision decision, double time)
    {
        if (decision.Failure is { } failure && !entry.InFallback)
            _events.Add(new RaceEvent(time, entry.Car.Id, "driver_fallback", failure));
        entry.InFallback = decision.Failure is not null;
        if (decision.Retire)
        {
            entry.RetirementReason = decision.Failure;
            if (entry.Pit.Phase == PitPhase.Requested)
                entry.Pit.Cancel();
            _events.Add(new RaceEvent(time, entry.Car.Id, "driver_retired", decision.Failure!));
        }

        DriveCommand command = decision.Command;
        if (!entry.Retired && _scoring.GetStatus(entry.Car).CompletedLaps < _laps - 1 &&
            command.Pit is { } compound && entry.Pit.TryRequest(compound, snapshot))
            _events.Add(new RaceEvent(time, entry.Car.Id, "pit_requested", compound.ToString()));
        PitPhase previousPhase = entry.Pit.Phase;
        DriverInput? pitInput = entry.Pit.Apply(entry.Car, snapshot, DeltaSeconds);
        if (entry.Pit.Phase != previousPhase)
            _events.Add(new RaceEvent(time, entry.Car.Id, "pit_phase", entry.Pit.Phase.ToString()));

        string? actualTires = ((ICarTires)entry.Car.Car).Compound(entry.Car.State);
        if (actualTires is not null && !string.Equals(actualTires, snapshot.TireCompound, StringComparison.Ordinal))
            _events.Add(new RaceEvent(time, entry.Car.Id, "tire_change", actualTires));
        entry.Car.Strategy = entry.Car.Strategy.WithSetting(GrandPrixPowertrain.DeploymentLadderIndex,
            pitInput.HasValue ? 0f : command.Deployment);
        DriverInput input = pitInput ?? command.ToDriverInput(snapshot);
        if (entry.BrakeBalance is { } balance)
        {
            float frontShare = balance.Select(snapshot.TrackS, input.DesiredAccel < 0f, UnderEntrantControl(entry));
            input = input with { Axles = new AxleBias(frontShare - SilverstoneBrakeBalance.DefaultFrontShare, 0f) };
        }
        entry.Car.ExternalInput = input;
        _raceModes?.Apply(index, entry.Car, snapshot, _trackView.Sample(snapshot.TrackS), command,
            !pitInput.HasValue && UnderEntrantControl(entry));
    }

    private static void WriteTelemetry(StreamWriter output, int tick, double time, RaceCarSnapshot car, PitPhase pit,
        int laps, float ersDrawKw, float ersRecoveryKw, RaceModesView? raceModes, float? frontBrakeShare)
    {
        var tires = car.Tires;
        string row = string.Create(CultureInfo.InvariantCulture,
            $"{tick},{time:F6},{car.Id},{car.Position.X:F4},{car.Position.Y:F4},{car.HeadingRadians:F6},{car.SpeedMetersPerSecond:F4},{car.TrackS:F4},{car.TrackD:F4},{laps},{pit},{car.TireCompound},{car.Resources[0].Fraction:F7},{ersDrawKw:F4},{ersRecoveryKw:F4},{car.AirVelocityDeficit:F6},{car.WakeDownforceLoss:F6},{tires[0].Wear:F7},{tires[1].Wear:F7},{tires[2].Wear:F7},{tires[3].Wear:F7},{tires[0].SurfaceTempC:F3},{tires[1].SurfaceTempC:F3},{tires[2].SurfaceTempC:F3},{tires[3].SurfaceTempC:F3}");
        if (raceModes is { } mode)
            row += string.Create(CultureInfo.InvariantCulture,
                $",{(mode.StraightMode ? 1 : 0)},{(mode.Overtake ? 1 : 0)},{(mode.PowerLimited ? 1 : 0)},{mode.LapRechargeLimitJoules - mode.RechargeRemainingJoules:F2},{mode.LapRechargeLimitJoules:F0}");
        if (frontBrakeShare is { } share)
            row += string.Create(CultureInfo.InvariantCulture, $",{share:F6}");
        output.WriteLine(row);
    }

    private static TireCompound Compound(string name, float grip, float wear, float heat) =>
        TireCompound.Of(new TireConfig { BaseMu = grip, WearScale = wear, HeatScale = heat }, $"grand_prix:formula/{name}");

    private sealed record RaceEntry(RaceCar Car, IGrandPrixDriver? Driver, PitService Pit)
    {
        public bool InFallback { get; set; }
        public SilverstoneBrakeBalance? BrakeBalance { get; set; }
        public string? StartFailure { get; set; }
        public string? RetirementReason { get; set; }
        public bool Retired => RetirementReason is not null;
    }
}

internal sealed record RaceRun(Standing[] Standings, int Ticks, TimeSpan WallClock, TimeSpan PhysicsTime);
