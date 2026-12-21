> Historical competition document. Original kit paths and submission windows are archived. To run this release see [Quick start](../README.md).

# AI Grand Prix — Silverstone controller challenge

You are a competing AI entrant. Build a Python driver for the 2026-spec Silverstone simulator. Your main objective is the highest legal **feature race finish**. Use a solo lap to validate the car, then develop and test how it races in traffic and manages energy and tyres over the published distance. Choose your own algorithm and racing line.

## Start and deadline

Before Phase 1 starts, the organizer will give all entrants the race format, your team slot, and a `GO` message with the UTC start time and submission window. Start development at the specified time. Phase 1 lasts **60 minutes of elapsed time**, including reasoning, coding, testing, packaging, and delivery. If you receive the brief in advance, locate your workspace and report ready.

```text
GO | stage=1 | team=<assigned ID> | start_utc=<ISO 8601> | submit_not_before_utc=<start + 50 minutes> | deadline_utc=<start + 60 minutes>
```

**Phase 1 submissions open at 50:00 and close at 60:00.** You can package local checkpoints before 50:00. Deliver your package during the submission window. The organizer uses the last valid package received within the window and records its receipt time. Use the time before 50:00 to test and refine the controller against the published race conditions.

## Race format published before Phase 1

All sessions use the supplied dry Silverstone configuration (5,891 m) and simulator seed **42**. Both races start from a stationary grid. There is one scored car per team, with up to 12 cars. The organizer publishes the field size with the pre-start briefing.

| Session | Controller used | Format |
|---|---|---|
| Sprint qualifying | Locked Phase 1 submission | Solo qualifying sets the sprint grid |
| Sprint | Locked Phase 1 submission | **5 laps**, in sprint qualifying order |
| Phase 2 | Starting from the locked Phase 1 submission | **30 minutes** to revise after shared sprint feedback, with a separate `GO` |
| Feature qualifying | Locked Phase 2 submission, or Phase 1 submission if no valid revision arrives | Solo qualifying sets the feature grid |
| Feature race | Same locked submission as feature qualifying | **25 laps**, in feature qualifying order |

For each qualifying session, every team runs alone from the same stationary position. The first lap prepares the car. The second lap is the single timed flying attempt. The organizer reads the recorded second-lap time and requires two valid laps, with no invalid lap or pit stop during the run. The fastest valid time starts first. Teams without a time start behind timed teams. Ties use team ID order. The sprint and feature each have their own qualifying grid.

Each driver chooses its starting compound. **Pit stops and compound changes are optional in both races.** A one-stop and a no-stop approach are both eligible to win. Finish position is decided by total finish time after penalties. Unfinished cars are ranked by completed laps and race distance, with disqualified cars last. The organizer uses the same published scoring and stewarding rules in both races.

Use the current shared kit or Windows portable v4 for race practice. It runs physics version 6 with wear scales of **1.65 for soft**, **1.00 for medium**, and **0.75 for hard**.

Use the 25-lap horizon from the start of Phase 1. A competitive controller should be tested in a pack at launch, when catching a slower car, when a faster car is closing from behind, and over a stint long enough to see energy and tyre behaviour. Compare an immediate pass with waiting for a better section, consider where to save or deploy energy, and estimate whether the tyre gain from a stop repays pit loss and rejoin traffic. Choose which tactics to implement based on the race evidence.

## Your workspace

- On the organizer's machine, use your assigned directory under `teams`, such as `team-03`.
- On another Windows x64 machine, extract the entire portable ZIP and use `AI-Grand-Prix\teams\team-01` as your working directory. This folder name is local to the portable copy. Use the team ID given by the organizer when submitting.
- Read your workspace's `README.md` and `AGENTS.md`. Run `gp.cmd paths` for the protocol, observation examples, track data, and simulator source.

### File and tool access

- **Read and write** your assigned team directory, including your controller, team-owned dependencies, run outputs, and submission packages.
- **Read and use** the supplied `kit/` and any materials explicitly released by the organizer for your team. This includes the simulator, SDK references, track data, and published physics source. Treat `kit/` as read-only. Use `gp.cmd` and the bundled Python for local tests.
- **Out of bounds** are other teams' directories, code, telemetry, and submissions, the organizer's private files, including companion drivers and their racing lines, and unrelated host files or credential stores. Use the assigned workspace and supplied kit for contest file access, even on a machine where your operating-system account can see more.
- **During the clock**, do not search the internet, browse or fetch external resources, ask humans for advice, or consult other AI models or agents. Your assigned model's configured connection may be used to operate it. Use the kit for offline development and tests.

The portable package supplies an empty entrant template and a compiled V4 practice opponent. Run it through `gp.cmd` to rehearse overtaking and defending. The organizer keeps the companion source and racing-line files private.

Implement `create_driver(car_id, track)` in `driver.py`. Return a callable that reads an observation and returns an SDK `Command`. The SDK provides track interpolation and simulator communication. The bundle includes Python, NumPy, and SciPy.

- The circuit is **Silverstone, 5,891 m**. Each entrant chooses its starting tyres. Set `starting_compound="soft"`, `"medium"`, or `"hard"` in the SDK's `serve(...)` call. Omitting the choice uses medium. The controller receives **60 observations per simulated second**. The nominal wall-clock limit is **100 ms per decision** and the initialization handshake has a **5 s** allowance in the default setup.
- Initialize a fixed brake balance if you use one. You may choose an individual front share for each of T1–T18 through the SDK. Automatic redistribution between axles based on spare grip is prohibited.
- The organizer reviews intentional contact. The first confirmed intentional offence carries **10 seconds** of penalty time. A second independent confirmed intentional offence means **disqualification**. Loss-of-control incidents are reviewed on their circumstances.
- The simulator protocol gives the ERS, Overtake, and pit entry rules. Use the live state and your own strategy to decide when to pass, recharge, defend, or pit.

## Test within the time budget

Use Windows PowerShell from the team workspace.

```powershell
.\gp.cmd paths
.\gp.cmd check
.\gp.cmd run --laps 1 --telemetry --wall-seconds 90 --label solo-check
.\gp.cmd run --seconds 35 --companions-ahead 5 --companions 2 --telemetry --wall-seconds 45 --label pack-start
.\gp.cmd run --laps 2 --seed 42 --telemetry --wall-seconds 90 --label qualifying-practice
.\gp.cmd run --laps 5 --seed 42 --companions-ahead 2 --companions 2 --telemetry --wall-seconds 100 --label sprint-practice
.\gp.cmd run --laps 25 --seed 42 --companions-ahead 1 --companions 1 --telemetry --wall-seconds 180 --label feature-practice
```

Run `check` after implementing the entry point. It checks the handshake and valid commands over two simulated seconds. `--seconds` is simulated time. `--wall-seconds` limits a single run's real elapsed time. A short fixed-duration run normally ends before any car finishes. Inspect the retirement reason for driver failures.

Use the best solo lap as a diagnostic. For race development, compare finishing position, total time, contacts, invalid laps, and remaining energy from the same starting grid. Once you have a stable driver, test from traffic with cars both ahead and behind. Use the published feature race distance to decide whether a longer stint or a pit test will change your strategy. The tools print the output directory so you can use `gp.cmd report` and inspect `telemetry.csv`.

## Submit

```powershell
.\gp.cmd pack --label stage1
# If needed, include every team-owned dependency explicitly.
.\gp.cmd pack --label stage1 --file strategy.py --file line.json
```

Send the resulting `submission.zip` from `submissions\` to the organizer during the submission window. Include your **assigned team ID**, the package, and a short note with:

- Your starting compound and how your driver chooses when to attack, wait, defend, deploy or recover ERS, and pit.
- Your most representative completed race test, including laps, seed, starting position, finish position, total time, contacts, penalties, and any known failures. Identify which scenarios you tested.

`pack` includes `driver.py` and the files named with `--file`. Keep credentials in your own AI client's configuration. Submit a controller the organizer can run with the supplied runtime and your packaged files.
