---
name: port-commands-v3
description: Port Commands V2 code to WPILib 2027 Commands V3, following docs/commands-v3.md. This repo is already on V3, so use it only for code copied in from a V2 repo, or as the record of what changed. Works one subsystem or one commands class at a time and treats the processInputs wiring as the gate.
---

# Port Commands to V3

**This repo's port is done.** Use this for V2 code copied in from another repo, such as a 2026
mechanism. Port it before it lands; do not mix V2 idioms into V3 code.

`docs/commands-v3.md` is the specification. Read it fully. Its API was compared with the WPILib
2027.1-1.0-beta sources; **re-diff the signatures when WPILib moves past that release**.
Report any difference rather than coding around it.

## Rules for this skill

- **One logical change per response.** Port one mechanism or one `*Commands` class at a time,
  scaffolds first, so every later mechanism is copied from V3 code. A multi-subsystem port needs
  the plan confirmed first.
- Drive, vision and BLine-related commands are High risk. State the behavior and the failure mode
  for each before changing it.
- A port must preserve behavior. No opportunistic refactors.

## Step 0 — Gate: does `Logger.processInputs()` still run?

V3 has **no `Subsystem.periodic()`**. Nothing calls a mechanism's `periodic()`, so a naive port
silently stops `Logger.processInputs()`: no inputs, no replay, no error. This is a Hard Stop.

Add the subsystem's `periodic()` to `RobotContainer.periodic()`, which runs before
`Scheduler.getDefault().run()`. `RobotContainerSmokeTest` fails when one is missing. Do not port
further until it passes.

## Step 1 — Port each factory

Use the factory table in `docs/commands-v3.md`. The key mappings:

| V2 | V3 |
|---|---|
| `Commands.startEnd(start, end, sub)` | `mech.run(co -> { start.run(); co.park(); }).whenExited(end).named(...)` |
| `Commands.run(action, sub)` | `mech.runRepeatedly(action).named(...)` |
| `Commands.runOnce(action, sub)` | `mech.run(co -> action.run()).named(...)` |
| `.withName(x)` | `.named(x)` — required by the compiler |
| `.withTimeout(double)` | `.withTimeout(Seconds.of(...))` |
| `Commands.waitUntil(c).withTimeout(t)` | `coroutine.waitUntil(c, Seconds.of(t))` — returns `timedOut()` |
| `finallyDo(end)` | `.whenExited(end)`, which runs on completion, cancel or interruption |

Rules that survive and get sharper:

- **No untimed wait.** Both `Command.waitUntil(cond)` and `coroutine.waitUntil(cond)` without a
  timeout are forbidden. Check every `WaitResult`, and log the timeout as an event.
- Factories stay in `*Commands`, not on the mechanism, even though `mechanism.run(...)` invites it.
- Every command is named; do not leave a bound command on `withAutomaticName()`.
- Naming convention `Subsystem_ActionVerb_Param` stays.
- Any loop that does not yield **freezes the whole robot program** — there is no preemption. Check
  every `while` in a coroutine body.

## Step 2 — Subsystems, defaults, triggers

- Subsystems implement `org.wpilib.command3.Mechanism`; override `getName()` instead of `setName`.
- Default commands: priority **below** `Command.DEFAULT_PRIORITY`, safe idle, never end. A mechanism
  with no default gets `idle()` — a motor mechanism still needs an explicit stop/hold default.
- Triggers: `whileTrue` is not restarted if the command ends while held; use `retryWhileTrue` only
  where V2's behavior must be kept. `debounce` takes a `Time`.
- Gyro reset uses a requirement-free command while disabled. While enabled, dispatch to a
  command that requires Drive so scheduler ownership is preserved. Keep Drive unavailable to
  motion commands while disabled.
- Cancellation flags: reach for priorities or scoped triggers first. If a flag stays, document when
  it is set and cleared.

## Step 3 — `frc/lib`

Already on V3: `LoggedTrigger` takes a `Time` in `debounce`, and `CommandLogger` uses
`Scheduler.addEventListener`. `ContinuousConditionalCommand` was deleted; see the class table in
`docs/commands-v3.md` for what replaces it.

## Step 4 — BLine events

BLine-Lib's `bline.commands.FollowPath` runs on the V3 scheduler. A bound event command must not
require the drive, which the path command owns.

## Step 5 — Verify

```
./gradlew compileJava
./gradlew spotlessCheck
./gradlew build
./gradlew run
```

Then: `RobotContainerSmokeTest` passes (default commands, names, the processInputs assertion); sim run of each ported command for activation, release, and timeout;
a replay of an old log to confirm inputs still process. Report anything that behaves differently
from V2.

## Tuning and demo behavior under OpModes

Characterization routines are Utility OpModes. `tune*` commands still run behind
`Triggers.tuningEnabled` (Utility mode plus the held button). If one becomes its own OpMode, **keep
the held dead-man button inside it**, and keep the rule that match code never reads a dashboard tunable. See `docs/tunables.md`.

## Related

- `docs/commands-v3.md`, `docs/2027-migration.md`, `.claude/rules/03-commands.md`
- `docs/skills.md` — how to run this skill in sim and on the robot
