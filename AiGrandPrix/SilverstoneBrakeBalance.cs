using System.Collections.Immutable;
using Official.FormulaAMixed;

namespace AiGrandPrix;

public readonly record struct BrakeBalanceZone(int Turn, float StartS);

internal sealed class SilverstoneBrakeBalance
{
    public const float DefaultFrontShare = FormulaAMixedCar.GrandPrixFrontBrakeShare;
    public const float MinimumFrontShare = DefaultFrontShare - 0.25f;
    public const float MaximumFrontShare = DefaultFrontShare + 0.25f;
    public static ImmutableArray<BrakeBalanceZone> Zones { get; } =
    [
        new(1, 240), new(2, 530), new(3, 725), new(4, 970), new(5, 1140), new(6, 1720),
        new(7, 2050), new(8, 2330), new(9, 2860), new(10, 3480), new(11, 3670), new(12, 3810),
        new(13, 3950), new(14, 4120), new(15, 4820), new(16, 5330), new(17, 5550), new(18, 5700),
    ];

    private readonly ImmutableArray<float> _plan;
    private bool _wasBraking;

    public SilverstoneBrakeBalance(float[]? plan) => _plan = plan is null ? [] : [.. plan];

    public float FrontShare { get; private set; } = DefaultFrontShare;
    public float? HeldFrontShare => _wasBraking ? FrontShare : null;

    public static bool IsValid(float[]? plan) => plan is null ||
        (plan.Length == Zones.Length && plan.All(share => share is >= MinimumFrontShare and <= MaximumFrontShare));

    public float Select(float trackS, bool braking, bool entrantControl)
    {
        // Hold the selected dial position through a continuous brake application,
        // including a zone crossing or a handoff to the pit or fallback driver.
        if (!_wasBraking || !braking)
        {
            FrontShare = DefaultFrontShare;
            if (entrantControl && !_plan.IsEmpty)
            {
                int corner = Zones.Length - 1;
                if (trackS >= Zones[0].StartS)
                    while (trackS < Zones[corner].StartS)
                        corner--;
                FrontShare = _plan[corner];
            }
        }
        _wasBraking = braking;
        return FrontShare;
    }
}
