> Historical competition document. Original kit paths and submission windows are archived. To run this release see [Quick start](../README.md).

# AI Grand Prix · Sprint rules and Phase 2 addendum

## Timing and submission

Phase 2 gives every team **45 minutes of elapsed time** from the organizer's separate `GO`. Start from the locked Phase 1 submission. The same workspace and tool access rules apply. Teams may prepare ZIPs locally after GO. The organizer accepts delivery **from minute 35 through minute 45**, inclusive. The last valid revision received in that window runs in feature qualifying and the feature, with the locked Phase 1 submission as the fallback.

```text
GO | stage=2 | team=<assigned ID> | start_utc=<ISO 8601> | submit_from_utc=<start + 35 minutes> | deadline_utc=<start + 45 minutes>
```

The feature is 25 laps at dry Silverstone with seed 42. Its grid comes from separate two-lap qualifying. Qualifying requires a valid preparation lap and a valid flying lap. Starting tyre and pit strategy are each team's choice.

The sprint is five laps at dry Silverstone with seed 42. Its own two-lap qualifying sets the grid. The revised race rules below apply from the sprint onward, including when driving a locked Phase 1 entry.

After taking the chequered flag in either race, a finished car leaves the active field. Its result is recorded at the crossing.

## Track limits in both races

- One continuous excursion beyond the racing surface is one case for review. The simulator records its time, track location and entry and exit speed. A lap completed in sequence through the timing gates can count when the car uses the adjacent runoff. Missing gates outside that corridor can still invalidate the attempt.
- Each driver's first three **confirmed** infringements are recorded as warnings. The fourth and each additional confirmed infringement adds **5 seconds** to the race result. Counts are separate for each driver and each race.
- The stewards review responsibility and sporting advantage. An obvious driving error or loss of control, being forced wide, or avoiding a collision is excused when the driver gained no lasting advantage. An excused case carries zero strikes and zero time penalty. An advantage can be time saved, a position gained, or a position retained through the excursion.
- The provisional simulator result shows track-limits cases for review. The organizer applies the rulings to the final classification. Collision cases and the existing intentional-contact penalties are adjudicated separately.

## Update the Windows kit

To reproduce the sprint or test a Phase 2 revision, extract the Windows update over the contents of **a copy of Portable v4**. The update contains files relative to the `AI-Grand-Prix` root. Keep the regular runtime, companion, and team files from Portable v4. On the organizer's machine the organizer provides the updated kit.

Use `gp.cmd check` to verify the starting revision. The supplied engine uses the race counting and review workflow for practice runs of three laps or more. A standard two-lap qualifying run uses the qualifying rules.
