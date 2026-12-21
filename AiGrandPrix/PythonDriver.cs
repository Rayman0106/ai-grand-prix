using System.ComponentModel;
using System.Diagnostics;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using StintegyEVO.Core.Racing;
using StintegyEVO.Core.Track;

namespace AiGrandPrix;

internal sealed class PythonDriverException(string reason, Exception? inner = null)
    : Exception($"Python driver failed ({reason}).", inner)
{
    public string Reason { get; } = reason;
    public bool IsTerminal => true;
}

/// <summary>One trusted worker for a whole race, speaking versioned NDJSON over its standard streams.</summary>
internal sealed class PythonDriver : IGrandPrixDriver, IAsyncDisposable
{
    private const int ProtocolVersion = 1;
    private const int MaximumResponseBytes = 4096;
    private const int MaximumRequestBytes = 4 * 1024 * 1024;
    private static readonly byte[] LineFeed = [(byte)'\n'];
    private static readonly UTF8Encoding Utf8 = new(encoderShouldEmitUTF8Identifier: false, throwOnInvalidBytes: true);
    private static readonly JsonSerializerOptions Json = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.SnakeCaseLower,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        Converters = { new JsonStringEnumConverter(JsonNamingPolicy.SnakeCaseLower) },
    };

    private readonly ProcessStartInfo _startInfo;
    private readonly TimeSpan _commandTimeout;
    private readonly byte[] _response = new byte[MaximumResponseBytes + 1];
    private Process? _worker;
    private Stream? _input;
    private Stream? _output;
    private Task? _stderr;
    private int _pending;
    private bool _ready;
    private bool _stopped;

    internal float[]? BrakeBalancePlan { get; private set; }
    internal TireCompoundChoice? StartingCompound { get; private set; }

    public PythonDriver(string pythonExecutable, string scriptPath, TimeSpan commandTimeout, params string[] arguments)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(pythonExecutable);
        ArgumentException.ThrowIfNullOrWhiteSpace(scriptPath);
        if (commandTimeout <= TimeSpan.Zero || commandTimeout.TotalMilliseconds > uint.MaxValue - 1)
            throw new ArgumentOutOfRangeException(nameof(commandTimeout));

        string fullScript = Path.GetFullPath(scriptPath);
        _commandTimeout = commandTimeout;
        _startInfo = new ProcessStartInfo(pythonExecutable)
        {
            WorkingDirectory = Path.GetDirectoryName(fullScript)!,
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardInput = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            StandardInputEncoding = Utf8,
        };
        _startInfo.ArgumentList.Add("-E");
        _startInfo.ArgumentList.Add("-B");
        _startInfo.ArgumentList.Add("-u");
        _startInfo.ArgumentList.Add("-X");
        _startInfo.ArgumentList.Add("utf8");
        _startInfo.ArgumentList.Add(fullScript);
        foreach (string argument in arguments)
            _startInfo.ArgumentList.Add(argument);
    }

    public async Task StartAsync(CircuitView track, string carId)
    {
        if (_worker is not null || _stopped)
            throw new InvalidOperationException("A Python driver can only be started once.");

        try
        {
            _worker = Process.Start(_startInfo) ?? throw new PythonDriverException("start_failed");
            _input = _worker.StandardInput.BaseStream;
            _output = _worker.StandardOutput.BaseStream;
            _stderr = _worker.StandardError.BaseStream.CopyToAsync(Stream.Null);
        }
        catch (Exception error) when (error is Win32Exception or InvalidOperationException or IOException)
        {
            Stop();
            throw new PythonDriverException("start_failed", error);
        }

        var samples = Enumerable.Range(0, checked((int)MathF.Ceiling(track.LengthMeters))).Select(s =>
        {
            TrackSample sample = track.Sample(s);
            return new
            {
                sample.S,
                sample.Center.X,
                sample.Center.Y,
                HeadingRadians = sample.Heading,
                WidthMeters = sample.Width,
                sample.Curvature,
                NormalX = sample.Normal.X,
                NormalY = sample.Normal.Y,
                LeftBufferMeters = sample.LeftBufferWidth,
                RightBufferMeters = sample.RightBufferWidth,
                sample.Grade,
                sample.BankSlope,
                sample.BankCurvature,
                sample.VerticalRate,
            };
        });
        byte[] request = JsonSerializer.SerializeToUtf8Bytes(new
        {
            Type = "init",
            Version = ProtocolVersion,
            CarId = carId,
            Track = new { track.LengthMeters, track.StartingLineS, Samples = samples, track.StraightModeZones,
                track.BrakeBalanceZones },
        }, Json);
        TimeSpan minimumHandshakeTime = TimeSpan.FromSeconds(5);
        (BrakeBalancePlan, StartingCompound) = await ExchangeAsync(request,
            _commandTimeout > minimumHandshakeTime ? _commandTimeout : minimumHandshakeTime,
            "init_timeout", reply => ReadReady(reply, track.BrakeBalanceZones is not null)).ConfigureAwait(false);
        _ready = true;
    }

    public DriveCommand Drive(in RaceObservation observation) => RequestCommandAsync(observation).GetAwaiter().GetResult();

    public Task<DriveCommand> RequestCommandAsync(RaceObservation observation)
    {
        if (_stopped)
            return Task.FromException<DriveCommand>(new PythonDriverException("worker_stopped"));
        if (!_ready)
            throw new InvalidOperationException("Start the Python driver before requesting commands.");

        RaceCarSnapshot self = observation.Self;
        byte[] request = JsonSerializer.SerializeToUtf8Bytes(new
        {
            Type = "observation",
            Version = ProtocolVersion,
            observation.Tick,
            observation.TimeSeconds,
            observation.DeltaSeconds,
            observation.CompletedLaps,
            observation.RaceLaps,
            observation.HeldFrontBrakeShare,
            observation.PitPhase,
            observation.RaceModes,
            Self = new
            {
                self.Id,
                self.Position.X,
                self.Position.Y,
                self.HeadingRadians,
                SpeedMps = self.SpeedMetersPerSecond,
                self.TrackS,
                self.TrackD,
                self.RaceDistanceMeters,
                self.Steering,
                self.Capabilities,
                MaximumBrakeDecelerationMps2 = self.MaximumBrakeDecelerationMetersPerSecondSquared,
                self.Tires,
                Compound = self.TireCompound,
                BatteryFraction = self.Resources.IsDefaultOrEmpty ? 0f : self.Resources[0].Fraction,
                self.YawRateRadiansPerSecond,
                self.SideslipAngleRadians,
                AirVelocityDeficit = observation.RaceModes.HasValue ? self.AirVelocityDeficit : (float?)null,
            },
            Cars = observation.Cars.Select(car => new
            {
                car.Id,
                car.Position.X,
                car.Position.Y,
                VelocityX = car.Velocity.X,
                VelocityY = car.Velocity.Y,
                car.HeadingRadians,
                SpeedMps = car.Speed,
                car.TrackS,
                car.TrackD,
                car.RaceDistanceMeters,
                car.PitPhase,
            }),
        }, Json);
        return ExchangeAsync(request, _commandTimeout, "timeout", reply => ReadCommand(reply, observation.Tick));
    }

    private async Task<T> ExchangeAsync<T>(byte[] payload, TimeSpan timeout, string timeoutReason, Func<JsonElement, T> decode)
    {
        if (Interlocked.Exchange(ref _pending, 1) != 0)
            throw new InvalidOperationException("A Python driver accepts one outstanding request.");
        try
        {
            if (_stopped || _worker is null || _worker.HasExited)
                throw new PythonDriverException("worker_exit");
            if (payload.Length > MaximumRequestBytes)
                throw new PythonDriverException("request_too_large");

            Task<T> exchange = ExchangeCoreAsync(payload, decode);
            try
            {
                return await exchange.WaitAsync(timeout).ConfigureAwait(false);
            }
            catch (TimeoutException error)
            {
                // Killing the worker closes the pipes. Observe any delayed fault from the interrupted I/O.
                _ = exchange.ContinueWith(static task => { _ = task.Exception; }, CancellationToken.None,
                    TaskContinuationOptions.OnlyOnFaulted | TaskContinuationOptions.ExecuteSynchronously, TaskScheduler.Default);
                throw new PythonDriverException(timeoutReason, error);
            }
        }
        catch (PythonDriverException)
        {
            Stop();
            throw;
        }
        catch (Exception error) when (error is JsonException or DecoderFallbackException)
        {
            Stop();
            throw new PythonDriverException("invalid_response", error);
        }
        catch (IOException error)
        {
            string reason = _worker?.HasExited == true ? "worker_exit" : "worker_io";
            Stop();
            throw new PythonDriverException(reason, error);
        }
        finally
        {
            Volatile.Write(ref _pending, 0);
        }
    }

    private async Task<T> ExchangeCoreAsync<T>(byte[] payload, Func<JsonElement, T> decode)
    {
        await _input!.WriteAsync(payload.AsMemory()).ConfigureAwait(false);
        await _input.WriteAsync(LineFeed.AsMemory()).ConfigureAwait(false);
        await _input.FlushAsync().ConfigureAwait(false);

        int count = 0;
        while (count < _response.Length)
        {
            int read = await _output!.ReadAsync(_response.AsMemory(count)).ConfigureAwait(false);
            if (read == 0)
                throw new PythonDriverException("worker_exit");
            int end = Array.IndexOf(_response, (byte)'\n', count, read);
            count += read;
            if (end < 0)
                continue;
            if (end == 0 || end != count - 1)
                throw new PythonDriverException("invalid_response");

            ReadOnlyMemory<byte> message = _response.AsMemory(0, end);
            _ = Utf8.GetCharCount(message.Span);
            using JsonDocument document = JsonDocument.Parse(message);
            return decode(document.RootElement);
        }
        throw new PythonDriverException("invalid_response");
    }

    private static (float[]? BrakeBalance, TireCompoundChoice? StartingCompound) ReadReady(
        JsonElement reply, bool supportsBrakeBalance)
    {
        Dictionary<string, JsonElement> fields = ReadFields(reply, "type", "version", "brake_balance", "starting_compound");
        CheckHeader(fields, "ready");
        TireCompoundChoice? startingCompound = fields.TryGetValue("starting_compound", out JsonElement starting)
            ? ReadCompound(starting) ?? throw new PythonDriverException("invalid_starting_compound")
            : null;
        if (!fields.TryGetValue("brake_balance", out JsonElement balance))
            return (null, startingCompound);
        if (!supportsBrakeBalance || balance.ValueKind != JsonValueKind.Array ||
            balance.GetArrayLength() != SilverstoneBrakeBalance.Zones.Length)
            throw new PythonDriverException("invalid_brake_balance");
        var plan = new float[balance.GetArrayLength()];
        int index = 0;
        foreach (JsonElement value in balance.EnumerateArray())
        {
            if (value.ValueKind != JsonValueKind.Number || !value.TryGetSingle(out plan[index++]))
                throw new PythonDriverException("invalid_brake_balance");
        }
        if (!SilverstoneBrakeBalance.IsValid(plan))
            throw new PythonDriverException("invalid_brake_balance");
        return (plan, startingCompound);
    }

    private static DriveCommand ReadCommand(JsonElement reply, int tick)
    {
        Dictionary<string, JsonElement> fields = ReadFields(reply,
            "type", "version", "tick", "steering", "throttle", "brake", "ers_deploy", "pit", "ers_harvest");
        CheckHeader(fields, "command");
        if (!fields.TryGetValue("tick", out JsonElement sequence) || !IsInteger(sequence, tick))
            throw new PythonDriverException("invalid_response");

        TireCompoundChoice? pit = null;
        if (fields.TryGetValue("pit", out JsonElement compound) && compound.ValueKind != JsonValueKind.Null)
            pit = ReadCompound(compound) ?? throw new PythonDriverException("invalid_response");
        var command = new DriveCommand(Number(fields, "steering"), Number(fields, "throttle"),
            Number(fields, "brake"), Number(fields, "ers_deploy"), pit,
            fields.ContainsKey("ers_harvest") ? Number(fields, "ers_harvest") : 0f);
        return command.IsValid ? command : throw new PythonDriverException("invalid_response");
    }

    private static Dictionary<string, JsonElement> ReadFields(JsonElement reply, params string[] permitted)
    {
        if (reply.ValueKind != JsonValueKind.Object)
            throw new PythonDriverException("invalid_response");
        var fields = new Dictionary<string, JsonElement>(permitted.Length, StringComparer.Ordinal);
        foreach (JsonProperty property in reply.EnumerateObject())
        {
            if (!permitted.Contains(property.Name, StringComparer.Ordinal) || !fields.TryAdd(property.Name, property.Value))
                throw new PythonDriverException("invalid_response");
        }
        return fields;
    }

    private static void CheckHeader(Dictionary<string, JsonElement> fields, string kind)
    {
        if (!fields.TryGetValue("type", out JsonElement type) || ReadString(type) != kind ||
            !fields.TryGetValue("version", out JsonElement version) || !IsInteger(version, ProtocolVersion))
            throw new PythonDriverException("invalid_response");
    }

    private static string? ReadString(JsonElement value) => value.ValueKind == JsonValueKind.String ? value.GetString() : null;
    private static TireCompoundChoice? ReadCompound(JsonElement value) => ReadString(value) switch
    {
        "soft" => TireCompoundChoice.Soft,
        "medium" => TireCompoundChoice.Medium,
        "hard" => TireCompoundChoice.Hard,
        _ => null,
    };
    private static bool IsInteger(JsonElement value, int expected) =>
        value.ValueKind == JsonValueKind.Number && value.TryGetInt32(out int actual) && actual == expected;

    private static float Number(Dictionary<string, JsonElement> fields, string key)
    {
        if (fields.TryGetValue(key, out JsonElement element) && element.ValueKind == JsonValueKind.Number &&
            element.TryGetSingle(out float value) && float.IsFinite(value))
            return value;
        throw new PythonDriverException("invalid_response");
    }

    private void Stop()
    {
        _stopped = true;
        if (_worker is null)
            return;
        try
        {
            if (!_worker.HasExited)
                _worker.Kill(entireProcessTree: true);
        }
        catch (InvalidOperationException) { }
        catch (Win32Exception) when (_worker.HasExited) { }
    }

    public async ValueTask DisposeAsync()
    {
        if (_worker is not { } worker)
            return;
        try
        {
            Stop();
            await worker.WaitForExitAsync().WaitAsync(TimeSpan.FromSeconds(2)).ConfigureAwait(false);
            if (_stderr is not null)
                await _stderr.WaitAsync(TimeSpan.FromSeconds(1)).ConfigureAwait(false);
        }
        catch (TimeoutException) { }
        catch (IOException) { }
        finally
        {
            worker.Dispose();
            _worker = null;
        }
    }
}
