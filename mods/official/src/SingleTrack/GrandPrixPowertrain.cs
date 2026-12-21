using System;
using System.Collections.Generic;
using StintegyEVO.Core.Cars;

namespace Official.SingleTrack;

/// <summary>Single-track Grand Prix powertrain with a fixed base output and a driver-managed ERS.</summary>
public sealed class GrandPrixPowertrain(bool useLegacyPhysics = false) : IPowertrain
{
    public const int DeploymentLadderIndex = CarPhysics.OutputLadderIndex;
    public const float BatteryCapacityJoules = 4_000_000f;
    public const float BaseDrivePowerWatts = 400_000f;
    public const float MaximumErsElectricalPowerWatts = 350_000f;
    public const float DeploymentEfficiency = 0.92f;
    public const float RegenEfficiency = 0.85f;
    private const float MinPowerSpeed = 8f;
    private float BaseOutputWatts => useLegacyPhysics ? 480_000f : BaseDrivePowerWatts;
    internal bool UsesRearAxleRecovery => !useLegacyPhysics;

    public static void SetRaceControls(CarState state, bool straightMode, bool overtake, bool powerLimited,
        float harvest, float rechargeLimitJoules)
    {
        state.Chassis().GrandPrixControls = new(straightMode, overtake, powerLimited, harvest, rechargeLimitJoules);
    }

    public static float LapRechargeJoules(CarState state) => state.Chassis().GrandPrixLapRechargeJoules;

    public static void ResetLapRecharge(CarState state) => state.Chassis().GrandPrixLapRechargeJoules = 0f;

    public IReadOnlyList<PowertrainResourceInfo> Resources { get; } = Array.AsReadOnly(
        new[] { new PowertrainResourceInfo("ers", "ERS charge", 0f) }
    );
    public ModeLadder OutputLadder { get; } = new("ERS deployment", "Off", "Full");

    public float DriveAccelerationLimit(
        in PowertrainState energy, float output, float speed, float massKg,
        float chassisForceCeiling, bool pushToPass = false
    ) => DriveAccelerationLimitForStep(energy, output, speed, massKg, chassisForceCeiling, 0f);

    internal float DriveAccelerationLimitForStep(
        in PowertrainState energy, float output, float speed, float massKg,
        float chassisForceCeiling, float dt, bool overtake = false, bool powerLimited = false,
        float harvestWatts = 0f
    )
    {
        float chargeJoules = Math.Clamp(energy.Primary, 0f, 1f) * BatteryCapacityJoules;
        float deployWatts = chargeJoules > 0f && harvestWatts == 0f
            ? DeploymentLimitWatts(speed, overtake, powerLimited) * ModeLadder.Settle(output)
            : 0f;
        if (dt > 0f)
            deployWatts = Math.Min(deployWatts, chargeJoules * DeploymentEfficiency / dt);

        return Math.Min(chassisForceCeiling, (BaseOutputWatts + deployWatts - harvestWatts / RegenEfficiency) /
                                          (massKg * Math.Max(speed, MinPowerSpeed)));
    }

    private float DeploymentLimitWatts(float speed, bool overtake = false, bool powerLimited = false)
    {
        if (useLegacyPhysics)
            return 120_000f;

        // FIA 2026 C5.2.7–8. The speed curves are on the DC side.
        float kmh = speed * 3.6f;
        float speedLimitKilowatts = overtake ? 7100f - 20f * kmh
            : kmh < 340f ? 1800f - 5f * kmh : 6900f - 20f * kmh;
        float maximumWatts = powerLimited && !overtake ? 250_000f : MaximumErsElectricalPowerWatts;
        float electricalWatts = Math.Clamp(speedLimitKilowatts * 1000f, 0f, maximumWatts);
        return electricalWatts * DeploymentEfficiency;
    }

    internal float RequestedHarvestWatts(in PowertrainState energy, float request, float availableJoules,
        float speed, float dt)
    {
        if (request <= 0f || speed < 14f)
            return 0f;
        float batteryRoom = (1f - Math.Clamp(energy.Primary, 0f, 1f)) * BatteryCapacityJoules;
        return Math.Min(Math.Min(MaximumErsElectricalPowerWatts * request, BaseOutputWatts * RegenEfficiency),
            Math.Min(batteryRoom, availableJoules) / dt);
    }

    public PowertrainSettlement Settle(
        in PowertrainState energy, float driveAccel, float brakeAccel, float speed,
        float massKg, float dt, bool pushToPass = false
    ) => SettleWithRecovery(energy, driveAccel, brakeAccel, speed, massKg, dt, out _);

    internal PowertrainSettlement SettleWithRecovery(
        in PowertrainState energy, float driveAccel, float brakeAccel, float speed,
        float massKg, float dt, out float recoveredWatts, float availableRechargeJoules = float.PositiveInfinity,
        float harvestWatts = 0f
    )
    {
        float chargeJoules = Math.Clamp(energy.Primary, 0f, 1f) * BatteryCapacityJoules;
        recoveredWatts = 0f;
        if (dt <= 0f)
            return new PowertrainSettlement(energy, 0f);

        // Any delivered wheel power over the fixed base output comes from the ERS.
        // Count only the axle force that survived the tyre grip limits.
        float deployedMechanicalWatts = Math.Max(0f, driveAccel * speed * massKg - BaseOutputWatts);
        float drawnJoules = Math.Min(chargeJoules, deployedMechanicalWatts * dt / DeploymentEfficiency);
        float requestedRecovery = driveAccel <= 0f
            ? RecoveredPowerWatts(brakeAccel, speed, massKg)
            : 0f;
        if (harvestWatts > 0f)
        {
            // The generator and the wheels share the same ICE power.
            float wheelWatts = driveAccel * speed * massKg;
            requestedRecovery = Math.Min(harvestWatts, Math.Max(0f, BaseOutputWatts - wheelWatts) * RegenEfficiency);
        }
        recoveredWatts = Math.Min(requestedRecovery, Math.Min(BatteryCapacityJoules - chargeJoules,
            availableRechargeJoules) / dt);
        float remainingJoules = Math.Clamp(chargeJoules - drawnJoules + recoveredWatts * dt, 0f, BatteryCapacityJoules);
        return new PowertrainSettlement(new PowertrainState(remainingJoules / BatteryCapacityJoules, energy.Secondary),
                                        drawnJoules / dt);
    }

    public float RecoveredPowerWatts(float brakeAccel, float speed, float massKg)
    {
        float brakePowerWatts = Math.Max(0f, brakeAccel * speed * massKg);
        return useLegacyPhysics ? Math.Min(120_000f, brakePowerWatts) * RegenEfficiency
            : Math.Min(MaximumErsElectricalPowerWatts, brakePowerWatts * RegenEfficiency);
    }

    public float ConsumableMassKg(in PowertrainState energy) => 0f;

    public float OutputAvailability(in PowertrainState energy) =>
        energy.Primary > 0f ? 1f : BaseOutputWatts / (BaseOutputWatts + DeploymentLimitWatts(0f));
}

internal readonly record struct GrandPrixRaceControls(
    bool StraightMode, bool Overtake, bool PowerLimited, float Harvest, float RechargeLimitJoules);
