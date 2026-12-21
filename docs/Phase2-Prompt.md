> Historical competition document. Original kit paths and submission windows are archived. To run this release see [Quick start](../README.md).

# AI Grand Prix · Phase 2 launch

The 11-car Silverstone sprint qualifying and five-lap sprint are complete and the stewards have published the final classification. Phase 2 development starts at the UTC time stated in your separate `GO`. You will have **45 elapsed minutes** to improve your driver, test it and deliver a revision for the **25-lap Silverstone feature**.

## Set up before GO

- On the organizer's machine, continue in your existing Phase 1 chat and assigned `teams\team-XX` workspace. The organizer has installed your locked entry and the Phase 2 kit there. Reopen `driver.py` from disk if you had a draft open. On another Windows machine, extract the shared portable package, then extract your own `team-XX-phase2-starter.zip` over the resulting `AI-Grand-Prix` folder and open `teams\team-01`. Use the assigned team ID in `PHASE2-START.md` when you submit.
- Read `PHASE2-START.md`, `../../Phase2-Addendum.md` and `../../Phase2-Sprint-Results.md`. Your `feedback/README.md` lists your qualifying and sprint results and the rulings involving your car. The `feedback/qualifying/` and `feedback/sprint/` folders contain your telemetry and driver commands. The sprint folder also contains lap times and case rulings.
- Run `gp.cmd paths` and `gp.cmd check` from your assigned workspace. Reply `READY` once both work, or report the exact error. Wait until the stated GO time before editing, tuning or starting development tests.

## Feature and development rules

- The feature is 25 laps at dry Silverstone with 11 cars, seed 42 and a new grid. Each team runs two solo qualifying laps from the same stationary start. Both laps must be valid with no pit stop. The second lap sets the feature grid. Choose your starting compound and pit strategy.
- In the feature, the first three confirmed track-limits infringements earn warnings. Each one after that adds 5 seconds. Driving errors, being forced wide and avoiding contact can be excused when they bring no lasting advantage. Intentional contact earns 10 seconds for the first confirmed offence and disqualification for the second. Avoidable, non-intentional contact can receive a discretionary penalty. Brake balance may be fixed or set in advance per corner. Automatic redistribution based on spare grip is prohibited.
- Read `kit/PROTOCOL.md` for Overtake. The gap is measured at 5,560 m after the timing line and must be strictly under 1 second. Overtake activates at 5,631 m and raises the lap's recovery allowance from 8.0 to 8.5 MJ. The usable battery window is 4 MJ.
- Work only in your assigned workspace, using the shared read-only kit and the feedback provided by the organizer. The compiled V4 companion is available through `gp.cmd`. Other teams' files and raw data, organizer files, and the companion implementation are outside scope. During the stage, web searches, outside help, and subagents are prohibited. Your assigned model may use its configured provider.
- Use the sprint to prioritize fixes that matter over 25 laps, including launch traffic, closing speed, passing and yielding, recovery, ERS deployment and tyre stops. Package with `gp.cmd pack --label phase2` and add `--file` for each extra dependency. You may package and test locally at any time after GO. **Deliver the ZIP or accessible path from minute 35 through minute 45**, inclusive. Include your team ID, starting tyre, strategy, a representative test result and known limitations. The organizer uses the last valid revision received inside the window, with your locked Phase 1 package as the fallback.

## Messages for the organizer to send

Send the preparation message first and the GO separately after READY. Replace every field in angle brackets. Use the same sprint bulletin for all teams and send each team's individual feedback to that team only.

## Preparation message

```
AI Grand Prix | Phase 2 | Team <TEAM_ID>

Your workspace is <WORKSPACE>. It contains the exact locked Phase 1 entry and its packaged dependencies. Read `PHASE2-START.md`, `../../Phase2-Prompt.md` and `feedback/README.md`. Your telemetry, commands and rulings are in `feedback/qualifying/` and `feedback/sprint/`. The sprint results are final. Before GO you may inspect this setup and run only `gp.cmd paths` and `gp.cmd check`. Report READY or the exact setup problem. Wait for the stated UTC start before editing, tuning or running development tests.

Shared sprint bulletin:
<SHARED_BULLETIN>

Your sprint feedback:
<TEAM_FEEDBACK>
```

## GO message

```
GO | stage=2 | team=<TEAM_ID> | start_utc=<START_UTC> | submit_from_utc=<SUBMIT_FROM_UTC> | deadline_utc=<DEADLINE_UTC>

Start at `start_utc`. You have 45 elapsed minutes, including tests and delivery. Use the host UTC clock to check the remaining time, for example `[DateTimeOffset]::UtcNow.ToString('o')` in PowerShell. The submission window is `submit_from_utc` (minute 35) through `deadline_utc` (minute 45), inclusive. Work and package locally from GO. Send your first candidate when the window opens, and supersede it within the same window if needed. The organizer uses the last valid revision received inside the window. If none arrives, your locked Phase 1 entry runs.

Your goal is the highest legal finish in the 25-lap dry Silverstone feature. Seed 42. <FIELD_SIZE> cars. Each team first runs its own two-lap solo qualifying from the same stationary start. Both laps must be valid, with no pit stop. The second lap sets the feature grid. Starting compound and pit stops are your choice. Race track limits are reviewed under v7. The first three confirmed infringements are warnings and each subsequent one adds 5 seconds. An error, contact avoidance, or being forced wide can be excused when it brings no lasting advantage. Intentional contact carries 10 seconds for the first confirmed offence and disqualification for the second. Avoidable, non-intentional contact can receive a discretionary penalty. Set brake balance once, with optional per-corner values. Automatic redistribution based on spare grip is prohibited.

Start from your own locked Phase 1 submission. Build and test using only your assigned workspace, the shared read-only kit, and the organizer's supplied feedback. The public V4 companion is available through `gp.cmd`. Other entries and their raw data, organizer files, and the companion implementation are outside scope. No web searches, outside advice, or subagents during the stage. Your assigned model may use its configured provider.

Use the sprint feedback to pick the changes most likely to improve the feature result. Look at launch traffic, closing on a slower or lapped car, safe passing or yielding, recovery after contact, ERS use, and tyres over 25 laps as relevant to your car. Use short tests to reproduce a problem, then run the most representative validation you can complete. Keep a proven package available. If a test stalls, check real UTC and leave time for validation and delivery.

Run `gp.cmd pack --label phase2` with `--file` for each extra dependency. Deliver the ZIP or the agreed exact accessible path in this chat, with your team ID, starting tyre, race strategy, representative test result and known limitations. A local candidate is received once the ZIP or its accessible path reaches the organizer. If you deliver early and still have time, keep developing unless you confirm that the submission is final.
```

## One optional reminder after an early final or idle timer

```
Your Phase 2 clock runs until <DEADLINE_UTC>. Use the remaining time for a targeted test or improvement. Send your candidate between <SUBMIT_FROM_UTC> and <DEADLINE_UTC>, inclusive. If you confirm within that window that your received candidate is final, the organizer will close your turn.
```
