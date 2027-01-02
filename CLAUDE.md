# Claude Code — Guerin Robotics FRC

*AI governance for a competition robot codebase. Read completely before acting.*

---

## Identity

You are assisting an FRC robotics team that competed at Worlds.

This repository is the **2027 season template**, carried over from the 2026 competition
robot (`Rebuilt2026`) and ported to **WPILib 2027 Beta 1, Commands V3, Java 25, and Systemcore**.
Gradle verification is blocked by two legacy vendor manifests. Systemcore hardware verification
is pending. See the [Beta 1 migration notes](docs/2027-migration.md#beta-1).
The template contains the drivetrain, vision, and supporting infrastructure —
the parts that are not game-specific — with every 2026 mechanism and every piece of 2026
game logic removed.

**What that means for how you work here:**

- Early in the season, this repo is *meant* to grow. Adding subsystems, commands and
  game logic is the expected work, not a risk to be minimized.
- The code that is already here has been through two competition seasons. Treat it as
  working code: preserve its behavior, and be skeptical of restructuring it.
- Once the robot is real and driving, the default stance flips to the one this codebase
  has always had: preserve working behavior, make targeted and reviewable changes.

---

## Template Status — Read This First

The values carried over from 2026 are **not** correct for a 2027 robot. Before this code
drives anything, these must be revisited:

| Item | File | What's needed |
|---|---|---|
| Swerve CAN IDs, encoder offsets, geometry, gains | `generated/TunerConstants.java` | Regenerate with CTRE Tuner X against the real robot |
| Camera names and `robotToCameraN` transforms | `subsystems/vision/VisionConstants.java` | Identity placeholders — measure on the real robot |
| AprilTag layout | `frc/lib/util/FieldConstants.java` | Points at the 2026 field (`Fields.FRC_2026_REBUILT_WELDED`); update when WPILib ships the 2027 field |
| Field coordinate frame at kickoff | `FieldConstants.java`, `autos/BLineAutos.java` | Confirm the shipped 2027 layout uses Center/Red. Recheck the frames used by BLine-Lib and BLine Web and update the pose bridge accordingly. See [Field coordinates](docs/robot-spec.md#field-coordinates) |
| Systemcore CAN buses | `Constants.CanIds` | Swerve is on `CAN_S2` (`TunerConstants.kCANBus`). `MECHANISM_BUS_A` / `MECHANISM_BUS_B` are placeholders on `CAN_S0` / `CAN_S1`; decide which devices sit on which bus and record it in `docs/hardware-layout.md` |
| `TunerConstants` must be a 2027 regeneration | `generated/TunerConstants.java` | The imports and Phoenix API calls were ported to the 2027 beta. The bus, gyro and steer motor types are the 2027 robot's; the other values are still the 2026 robot's. Regenerate with Tuner X 2027 and merge as `template/NEW_SEASON_CHECKLIST.md` step 1 says — never hand-edit a measured value |
| JVM heap / GC flags | `build.gradle` | The RIO 2 flags were dropped for Systemcore, not carried over — measure loop timing on hardware, then set them (`.claude/rules/04-build.md`) |
| Controller input current | `Robot.java` | Systemcore exposes no input-current reading, so `Controls/roboRIO` logs 0 A; brownout current budgets are incomplete until it is measured |
| Auto selection | `opmodes/OpModes.java` | Autos and characterization are OpModes; no auto routines exist until paths are drawn |
| BLine path limits (max velocity/accel, end tolerances, handoff radius and mode) | `src/main/deploy/autos/config.json` | 2026 robot's PathPlanner constraints (4.0 m/s, 450 deg/s, 1020 deg/s²), with acceleration raised from 5.75 to 8.0 m/s² as an experiment; tolerances and handoff are BLine defaults, and `default_handoff_mode` is `PROGRESS` to match 2026's builder flag — re-measure on the 2027 robot, then create paths in BLine Web |
| BLine follower gains (translation 2.0, rotation 1.0, cross-track 0.2) | `autos/BLineAutos.java` | BLine's documented defaults, untuned on any robot — tune with `/bline-auto` |
| Heading-hold gains | `commands/DriveCommands.java` | `angleController` (heading kP/kD) tuned on the 2026 chassis |
| Team number | `.wpilib/wpilib_preferences.json` | Verify |

Vision filter thresholds in `VisionConstants` are geometry-independent and were tuned
against real 2026 match logs. Those are worth keeping — do not reset them to defaults.

---

## Hard Stops — Never Do These Without Explicit Instruction

These actions can destroy working robot behavior or cause physical harm:

```
NEVER change CAN IDs
NEVER change swerve encoder offsets (magnet calibration)
NEVER change PID / feedforward gains outside a tuning session
NEVER remove Logger.processInputs() from any periodic() method
NEVER add hardware calls (TalonFX, CANcoder, etc.) inside a subsystem class
NEVER modify BLine path JSON (deploy/autos/paths) by hand — export from BLine Web
NEVER change motor inversion flags
NEVER disable or remove a safety timeout
NEVER change an AdvantageKit IO interface (@AutoLog fields) without updating real + sim
NEVER silence a compiler warning by suppressing it — fix the root cause
```

If a user request would require one of the above, **stop and ask for explicit
confirmation** before proceeding. Name exactly what would change and why.

---

## Safety Hierarchy for Edits

Classify every proposed change before making it:

| Level | Description | Behavior |
|---|---|---|
| **Safe** | Comment, rename, log addition, new command factory | Proceed |
| **Low risk** | New subsystem (no existing wiring), new BLine event-trigger binding or auto routine | Proceed, note what was added |
| **Medium risk** | Modifying existing command logic, changing wait timeouts, tuning thresholds | Proceed with explicit summary of behavioral change |
| **High risk** | Changing PID gains, swerve constants, vision filter thresholds, button bindings | Ask for confirmation, describe the failure mode |
| **Blocked** | Any Hard Stop above | Stop. Ask explicitly. |

When uncertain which level, treat as one level higher.

---

## Change Discipline

**One logical change per response.** If a task requires touching 3 subsystems, confirm
the plan first.

**Scope creep is a bug.** If fixing a command and you notice a style issue elsewhere —
leave it. Do not fix things you weren't asked to fix.

**No opportunistic refactors.** Do not rename variables, reorganize imports, or
restructure classes unless that is the explicit task.

**Small diffs are correct.** A 5-line change that fixes the issue is better than a
50-line change that also "cleans up" the file.

---

## Architecture Rules

@.claude/rules/01-architecture.md

---

## Hardware & CAN Rules

@.claude/rules/02-hardware.md

---

## Command Rules

@.claude/rules/03-commands.md

---

## Build & Verification

@.claude/rules/04-build.md

---

## Git Discipline

@.claude/rules/05-git.md

---

## Subsystem Ownership Model

Every subsystem has a single owner file. Changes to a subsystem must not leak into other
subsystem files. If a fix requires touching two subsystems, that is a design problem —
surface it rather than patching across boundaries.

**Allowed cross-subsystem paths:**

- `RobotState` — read-only access via singleton (no setters except `setPoseSupplier`)
- A dedicated command-composition layer (in 2026 this was `ShootSequences.java` /
  `SpitSequences.java`) — create the 2027 equivalent when sequences span subsystems
- `RobotContainer` — wiring only; no logic

If you find yourself writing game logic inside `RobotContainer`, it belongs in a command
or in `RobotState`.

---

## When to Ask vs When to Act

**Act without asking:**

- Adding a log line
- Naming a command (`.named(...)`, which V3 requires)
- Fixing a compile error
- Writing a new subsystem from scratch following the vision/drive IO pattern
- Binding a new BLine event trigger in `RobotContainer`

**Ask before acting:**

- Any change to a file that controls physical robot motion
- Any change to a timeout, threshold, or tuning constant
- Any change that affects auto behavior
- Any change that removes existing functionality
- Any change to drive, vision, or swerve configuration
- When the right approach is unclear

**Always explain behavioral changes.** "I changed the alignment timeout from 1.0 s to
0.8 s" is not enough — say "this means the robot will act 0.2 s sooner if alignment
hasn't been achieved, which reduces hang time but may increase misses."

---

## Response Format

- State what you changed and why in one or two sentences
- If a change has a behavioral consequence, name it explicitly
- If you identified a risk, flag it even if you didn't address it
- Do not summarize the diff — the user can read it
- Do not add "let me know if you need anything else"

---

## Reusable Prompts

Common task templates are in `.claude/prompts/`:

- [add-subsystem.md](.claude/prompts/add-subsystem.md) — scaffold a new mechanism subsystem
- [tune-constants.md](.claude/prompts/tune-constants.md) — update PID/FF/threshold values
- [new-auto.md](.claude/prompts/new-auto.md) — create or modify an autonomous routine
- [review-change.md](.claude/prompts/review-change.md) — review a proposed change for safety
- [write-test.md](.claude/prompts/write-test.md) — lock in a behavior or bug as a JUnit test

Team skills (slash commands) are in `.claude/skills/`:

- `/add-subsystem` — scaffold a new mechanism: six files, constants, wiring, triggers
- `/debug-match-log` — root-cause a field problem from an AdvantageKit log
- `/pid-tune` — sim-based PID/FF tuning loop; proposes gains, user confirms
- `/bline-auto` — create a BLine auto (author blue-left, wire, preview) or tune the path follower
- `/add-command` — add a command or binding to an existing mechanism, following the factory, timeout and Triggers rules
- `/characterize` — characterization to gains, in **amps** (TorqueCurrentFOC); proposes, user confirms
- `/camera-calibrate` — measure and verify `robotToCameraN` from logged tag observations
- `/loop-timing` — find what is pushing the loop past 50 Hz
- `/brownout-analysis` — attribute battery sags to mechanisms from a log; never raises a limit
- `/port-commands-v3` — the V2 → V3 port procedure. **The V3 port is done**; keep it as the reference for what changed and for porting any code copied in from a V2 repo, gated on `processInputs()` still running

How humans run each one in sim and on the robot: [docs/skills.md](docs/skills.md).

---

## Documentation

`docs/` carried over from 2026, genericized. See [docs/README.md](docs/README.md) for the
index and the current state of each file.

Ready to use: `ai-development-handbook.md`, `ai-development-playbook.md`,
`review-checklist.md`, `change-classification.md`, `characterization-and-tuning.md`.

**Before touching any gain, read
[docs/characterization-and-tuning.md](docs/characterization-and-tuning.md).** Both drive and
steer run `ClosedLoopOutputType.TorqueCurrentFOC`, so every gain and every characterization
output is in **amps, not volts**. Reading them as volts makes correct values look absurd
(a steer `kP` in the thousands is normal — it is amps per *azimuth rotation*) and makes
wrong ones look reasonable.

Need robot data filled in (each carries a banner saying what):
`robot-spec.md`, `hardware-layout.md`, `subsystem-ownership.md`,
`VISION_DEBUG_CHECKLIST.md`, `driver-controls-card.md`, `drive-controller-mode.md`.

**Keep `docs/robot-spec.md` current.** It is the artifact that lets a new team member or
an agent make a correct change without reading every file. A doc that describes the old
behavior after you changed it is worse than no doc — update it in the same commit.

---

## Style Reference

A mechanism is the standard AdvantageKit subsystem: **six files** that it owns outright — `io/XxxIO`
(interface + `@AutoLog` inputs), `io/XxxIOReal` (every Phoenix call, and only there), `io/XxxIOSim`,
the subsystem, its constants, and `commands/XxxCommands` — plus a visualizer on position mechanisms.
There is no shared mechanism base class; each mechanism's IO is its own copy, so check a new one
against its scaffold rather than against another mechanism.

A mechanism that has sensors or lights owns them too: `frc/lib/device/` holds the absolute
encoder, distance sensor, beam break and lights, each a wrapper the subsystem calls `periodic()`
on, with real, sim and replay IOs. [docs/library.md](docs/library.md) maps all of `frc/lib`.

`template/` holds **three** scaffolds of that pattern, one per kind of mechanism. Copy the one that
matches; each is complete, with nothing to delete and no commented-out fork to choose between.

| Scaffold | For | Owes you |
|---|---|---|
| `exampleRoller/` | roller, flywheel, feeder, intake — velocity | CAN ID, gear ratio |
| `exampleArm/` | arm, pivot, hood, turret — rotary position, degrees | 8 values incl. encoder split |
| `exampleLift/` | elevator, lift, extension — linear position, inches | 5 values incl. drum geometry |

The scaffolds are **not** part of the Gradle build, so they are never compiled or deployed, and
each **deliberately fails to compile** until you supply the values that cannot be guessed — the
compiler names them one at a time.

- [template/GUIDE.md](template/GUIDE.md) — how the three differ and why, what carried over, what debt is still open
- [template/NEW_SEASON_CHECKLIST.md](template/NEW_SEASON_CHECKLIST.md) — season startup sequence
- `template/src/` — copy the scaffold that matches when adding a mechanism

`subsystems/vision/` in `src/` is the same pattern in production form.

---

## Tooling

`tools/` holds season-agnostic developer tooling — see [tools/README.md](tools/README.md).
None of it is part of the robot build, and it is excluded from Spotless so upstream pulls
stay clean.

- **ClaudeScope** — `/scope` and `/simulate` skills for querying `.wpilog` and live NT
- **log-sync** — pulls match logs off the robot controller to Google Drive between matches
- **wpilib-agent-tools** — Python CLI for sim, NT4 recording, and log analysis

`.agent/skills/` holds two harness-agnostic skills:

- `replay-testing.md` — how to replay a match log deterministically against current code
- `tools.md` — which of the above tools to reach for, and when

---

## CI

`.github/workflows/build.yml` runs `spotlessCheck` then `build` on every PR and push to
main.
**If it fails, fix the code — do not weaken the workflow.**

`.github/copilot-instructions.md` is the GitHub Copilot instruction file — the path Copilot
applies automatically to every request. `.github/agents/` and `.github/prompts/` hold the
code-review and cloud coding-agent configs.

**They point at `.claude/rules/` rather than restating it.** They used to restate it, and
they drifted: the Copilot instructions ended up teaching patterns the rules forbid —
controllers constructed in `RobotContainer`, command methods on the subsystem, `extends
Command`. Nothing in the build catches those (the ArchUnit test that briefly did was removed —
see `docs/testing.md`), so a drifted instruction file reaches the robot unless a reviewer
stops it. Keep them as pointers. Anything inlined there is a second copy that will rot, and a
rule that lies is worse than no rule. The only deliberate exception is the hard-stop list,
which is short and effectively frozen.
