---
name: simulate
description: Use when asked to simulate the FRC robot, test behavior in simulation, analyze robot performance without hardware, or run auto/teleop in a virtual environment. Trigger on: "/simulate", "run the sim", "test in simulation", "simulate auto", "simulate teleop", "run simulation".
---

# Simulate — FRC Robot Simulation with ClaudeScope

Launches WPILib robot simulation, connects ClaudeScope to the live NT4 feed, and runs a goal-driven investigation: observe, enable, collect data, tune, report — fully headless.

## Trigger

`/simulate <goal>` — goal is natural language describing what to test or analyze.

- `/simulate run auto and check drive path accuracy`
- `/simulate verify shooter PID holds 3000 rpm`
- `/simulate check superstructure state transitions during teleop`

---

## Step 0 — Prerequisites Check

**Do this before launching anything.** Read `<robot-project>/src/main/java/frc/robot/Robot.java` and check if `simulationPeriodic()` contains the NT sim-control block. If missing, apply it now — do not skip this step.

**Add to `simulationPeriodic()` after `robotContainer.updateSimulation()`:**
```java
var nt = NetworkTableInstance.getDefault();
boolean autonomous = nt.getEntry("/Sim/Autonomous").getBoolean(false);
boolean utility = nt.getEntry("/Sim/Test").getBoolean(false);
boolean conflictingModes = autonomous && utility;
DriverStationSim.setEnabled(!conflictingModes && nt.getEntry("/Sim/Enable").getBoolean(false));
DriverStationSim.setRobotMode(
    autonomous && !utility
        ? RobotMode.AUTONOMOUS
        : utility && !autonomous ? RobotMode.UTILITY : RobotMode.TELEOPERATED);
DriverStationSim.notifyNewData();
```

**Add imports if missing:**
```java
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
```

> **2027 OpModes (not verified in sim):** the robot program is now chosen by OpMode, not just mode. `DriverStationSim.setOpMode(long)` takes an OpMode id, which this snippet does not set, so the robot may enable with no OpMode selected. Work out how to pick the id of a `frc.robot.opmodes.OpModes` entry (and add a `/Sim/OpMode` key) the first time you run this on the 2027 template. `/Sim/Test` now means the `UTILITY` mode.

> WPILib simulation's DS enable state is internal to HALSim — not exposed as an NT key by default. This hook is the only way to enable the robot from outside the process. The FRC DS app and SimGUI both use a custom HALSim protocol Claude cannot interact with.

---

## Phase 1 — Setup

1. **Find the robot project path** — check memory and CLAUDE.md first; if not found, search upward from cwd for `build.gradle` containing `GradleRIO`; ask the user if still not found
2. **Launch the sim** using the **PowerShell tool** with `run_in_background: true` — the Bash tool (Git Bash) cannot run `.bat` files:
   ```powershell
   .\gradlew.bat run 2>&1
   ```
3. **Poll until NT is live** — retry every 3s, up to 90s timeout (Gradle + JVM startup is slow). Use **PowerShell tool**:
   ```powershell
   $session = $null
   for ($i = 0; $i -lt 30; $i++) {
     $r = ClaudeScope connect 127.0.0.1 2>&1
     if ($r -match 'session_id') { $session = ($r | ConvertFrom-Json).session_id; break }
     Start-Sleep 3
   }
   ```
4. **Enumerate all fields:**
   ```powershell
   ClaudeScope info --session <id>
   ```

---

## Phase 2 — Discover

1. Parse the goal → identify relevant subsystems
2. Map to NT field paths using AdvantageKit patterns. For field poses and auto geometry,
   read this template’s Center/Red coordinates as documented in `docs/robot-spec.md`:
   - Subsystem outputs: `/AdvantageKit/RealOutputs/<Subsystem>/<Field>`
   - Robot state: `/AdvantageKit/DriverStation/<Field>`
3. Determine required robot mode:

| Goal type | Robot mode |
|---|---|
| Observe initialized state | Disabled — no enable needed |
| Test teleop behavior | `Autonomous=false`, `Test=false`, `Enable=true` |
| Run autonomous routine | `Autonomous=true`, `Test=false`, `Enable=true` |
| Run Utility OpMode | `Autonomous=false`, `Test=true`, `Enable=true` |

---

## Phase 3 — Execute

### Selecting an Autonomous Routine

Write to `<prefix>/selected` — the robot reads this and updates `active` on the next loop:
```powershell
$env:MSYS_NO_PATHCONV=1
ClaudeScope set "/SmartDashboard/Auto Choices/selected=Left Trench Mid Rush (double)" --session <id>
```

Verify the exact option name first so the chooser accepts it:
```powershell
ClaudeScope get "/SmartDashboard/Auto Choices/options" --session <id>
```

> Do **not** write to `active` — ClaudeScope will return an error if you try, because the robot re-publishes that field every loop and will immediately overwrite it.

### Enabling the Robot

Disable before switching modes, clear the unused flag or flags, then enable. The snippet keeps
the robot disabled if both mode flags are true. Use PowerShell:
```powershell
# Autonomous
ClaudeScope set "/Sim/Enable=false" --session <id>
ClaudeScope set "/Sim/Test=false" --session <id>
ClaudeScope set "/Sim/Autonomous=true" --session <id>
ClaudeScope set "/Sim/Enable=true" --session <id>

# Teleop
ClaudeScope set "/Sim/Enable=false" --session <id>
ClaudeScope set "/Sim/Test=false" --session <id>
ClaudeScope set "/Sim/Autonomous=false" --session <id>
ClaudeScope set "/Sim/Enable=true" --session <id>

# Utility
ClaudeScope set "/Sim/Enable=false" --session <id>
ClaudeScope set "/Sim/Autonomous=false" --session <id>
ClaudeScope set "/Sim/Test=true" --session <id>
ClaudeScope set "/Sim/Enable=true" --session <id>
```

> The robot only subscribes to `/Sim/Enable`, `/Sim/Autonomous`, and `/Sim/Test`, so ClaudeScope
> can write them.

### Collecting Data

**Finding the exact auto enable time** — use DS transitions:
```powershell
ClaudeScope range /AdvantageKit/DriverStation/Enabled --start 0 --end 0 --session <id>
ClaudeScope range /AdvantageKit/DriverStation/Autonomous --start 0 --end 0 --session <id>
```

**Time-in-state analysis pattern:**
1. Find exact enable time `T` from DS Enabled transitions (above)
2. Query `range` from `T` → end of the period — if the state hasn't changed since before `T`, the carry-over value is returned as the first point
3. For each segment, duration = next_timestamp − current_timestamp (last segment ends at window boundary)
4. Sum durations by state value

| Command | Use for |
|---|---|
| `range` | Time-series data; returns carry-over point if no changes occurred in window |
| `get` | Value at or before `--time`; `--time 0` returns latest |
| `stats` | mean/min/max/quartiles for numeric fields |
| `find-bool` | Time windows where a boolean was true/false |
| `find-threshold` | Time windows where a value was in a range |

**Disable when done collecting:**
```powershell
ClaudeScope set "/Sim/Enable=false" --session <id>
```

---

## Phase 4 — Report

1. Analyze collected data against the goal — surface specific anomalies, tracking errors, unexpected state transitions with timestamps and values
2. Propose concrete next steps: code changes, gain adjustments, logic fixes
3. Disconnect ClaudeScope:
   ```powershell
   ClaudeScope disconnect --session <id>
   ```
4. Terminate the sim process:
   ```powershell
   Stop-Process -Name "java" -ErrorAction SilentlyContinue
   ```
5. **Revert any temporary code changes** if any were made

---

## Constraints

| Constraint | Detail |
|---|---|
| Windows build | Use PowerShell tool + `.\gradlew.bat`, never Bash tool (Git Bash can't run `.bat`) |
| Build time | First run: 60–90s — use the full polling timeout |
| NT only in SIM | `NT4Publisher` only — no `.wpilog` written in SIM mode |
| Struct fields | Type `structschema` = raw bytes — note as undecodable |
| Path prefix | `MSYS_NO_PATHCONV=1` only needed in Bash tool, not PowerShell |
| SendableChooser | Write to `<prefix>/selected`; do not write to `active` (robot-owned, error returned) |
