# New Season Checklist

Work through this top to bottom. Many items have dependencies.

Items marked **[done]** were completed when this template was created from the 2026 robot —
they're listed so you know they're handled, not so you redo them.

---

## Before Kickoff — Infrastructure

- [x] **[done]** Repo created from this template (not forked from the 2026 robot)
- [x] **[done]** `frc/lib/` (all shared utilities) carried over
- [x] **[done]** `subsystems/drive/` carried over
- [x] **[done]** `subsystems/vision/` carried over with tuned filter thresholds
- [x] **[done]** `Robot` / `Constants` / `RobotContainer` in AdvantageKit template shape
- [x] **[done]** `RobotState` reduced to pose / velocity / geometry helpers
- [ ] Verify team number in `.wpilib/wpilib_preferences.json`
- [ ] Configure `tools/log-sync` with the 2027 team-number IP and **verify one upload
      actually works** — do this at season start, not the night before an event
- [x] Port to WPILib 2027 and Commands V3. See the [migration notes](../docs/2027-migration.md)
      for pinned vendor dependencies and the [command guide](../docs/commands-v3.md) for V3 patterns.
- [ ] Run the desktop build after the Beta 1 BLine-Lib and Grapple updates and complete Systemcore bring-up
- [ ] Update `FieldConstants.aprilTagLayout` to the 2027 field as soon as WPILib ships it

## Kickoff Week — Game Modeling

- [ ] When the 2027 field ships, check the native WPILib origin before updating `FieldConstants`.
      Confirm the new layout uses Center/Red, as the Beta 1 layout does. Recheck
      BLine-Lib and BLine Web's frames and dimensions, then verify the pose bridge and preview
      for both alliances before the first deploy.
- [ ] Before updating to BLine-Lib beta.4 or later, follow the
      [beta.4 steps](../docs/2027-migration.md#bline-lib-beta4): its field origin changes
- [ ] When BLine releases more 2027 support (e.g. a Center/Red field), decide whether to keep
      authoring blue-left or move to red-left; see `docs/autos.md` ("TODO (when BLine releases
      more 2027 support)")

- [ ] Add 2027 field geometry to `frc/lib/util/FieldConstants.java` (scoring elements, zones, lines)
- [ ] Add scoring targets and any zone classification to `RobotState`
- [ ] Fill in `Constants.CanIds` as devices are assigned — one constants file, no `HardwareConstants`
- [ ] Replace `Waits.MECHANISM_READY_SECONDS` / `TOTAL_TIMEOUT_SECONDS` with measured values and
      rename them for what they gate
- [ ] Sketch the mechanism list and assign each a subsystem name before writing any code

## Robot Build — Hardware Setup

- [ ] Assign CAN IDs for all new mechanism motors; comment the bus (the assigned Systemcore CAN port; `CAN_S2` is the drivetrain)
- [ ] Zero all CANcoder magnet offsets for pivoting mechanisms
- [ ] Physically measure every camera position → update `VisionConstants.robotToCameraN`
      (they are identity placeholders right now — vision is meaningless until this is done)
- [ ] Set camera names in `VisionConstants` to match the coprocessor config
- [ ] Delete unused cameras from **all three** `RobotContainer` branches (REAL, SIM, REPLAY)
- [ ] Write `docs/hardware-layout.md` as devices are assigned — do not defer this

---

## Drivetrain Bring-Up — DO THESE IN ORDER

**Read [docs/characterization-and-tuning.md](../docs/characterization-and-tuning.md) before
starting.** Gains are in **amps**, not volts — the drivetrain runs `TorqueCurrentFOC`.

Every step depends on the ones above it. Out of order, you get numbers that look plausible
and are wrong. If you only remember one thing: **measure top speed and slip current LAST.**

### Stage 1 — Configure (nothing moves yet)

- [ ] **1.** Run CTRE Tuner X Swerve Project Generator and **merge** the result into
      `generated/TunerConstants.java`
      - Take from the export: CAN IDs, encoder offsets, inversions, gear ratios, wheel radius, module
        positions and motor types
      - Keep ours: the TODO notes, `TorqueCurrentFOC` output types, gains, slip current and current
        limits. The export defaults to **voltage** output and voltage gains. Never mix its gains with
        our output types: ours are in amps
      - Check `kCANBus` is `new CANBus(CANPort.CAN_S2)`, and keep `kCANSpeedStatus` above it. The
        export does not have that line, and without it the bus runs CAN 2.0
      - Install CTRE's experimental `ctre-canfd` package on the Systemcore, from
        [CTRE's downloads](https://github.com/REVrobotics/SystemCoreTesting/blob/main/CTR-Phoenix.md#downloads).
        Match it to the Systemcore OS version and reinstall it after re-imaging. Then check
        `CANBus/CAN_S2/IsCANFD` is true and no CAN FD fault shows. Keep a CANivore in the pit as CTRE's
        recommended fallback
      - Check the motor types are `TalonFX_Integrated_KrakenX60` (drive) and
        `TalonFX_Integrated_KrakenX44` (steer). CTRE's Beta 1 example uses plain `TalonFX_Integrated`,
        which does not exist in Phoenix 6 `27.0.0-beta-1`
      - If you replace the whole file instead, change its package to `frc.robot.generated`, and remove
        the `CommandSwerveDrivetrain` import and `createDrivetrain()`
      - Set `kSteerInertia` and `kDriveInertia`. They affect simulation only. AdvantageKit's 2027
        template uses 0.004 and 0.025; this file still has 0.01 for both
      - Retune steer: the gains were tuned on X60 motors, and an X44 makes about 23% less torque per
        amp. Check `CANBus/CAN_S2/Utilization` stays under 0.8 with everything running
- [ ] **2.** Verify every swerve CAN ID against the physical robot
- [ ] **3.** Run the Tuner X encoder-offset wizard; physically zero each module
      → `k*EncoderOffset`
- [ ] **4.** Check drive and steer direction at low output → `k*Inverted`
      *(inversion changes are a Hard Stop — verify, don't guess)*

### Stage 2 — Sensors (before anything is measured from motion)

- [ ] **5. Perform Pigeon 3 mount calibration** in Tuner X on a flat, level surface
- [ ] **6.** Set the result in `TunerConstants.pigeonConfigs`:
      `new Pigeon3Configuration().withMountPose(new MountPoseConfigs()
      .withMountPoseYaw(..).withMountPosePitch(..).withMountPoseRoll(..))`
      *(required: it is `null` today, and `null` resets the calibration Tuner X saved on the
      device every time the robot code starts)*
- [ ] **7.** Verify: level robot reads ≈0 pitch/roll; pushing it straight by hand holds
      heading; spinning it 360° by hand returns to the start

### Stage 3 — Geometry

- [ ] **8. Run wheel radius characterization** (Driver Station → Utility → Drive Wheel Radius Characterization → enable → let it spin at
      least two full rotations → **disable to print results**) → `kWheelRadius`
      *(must come after Pigeon calibration — it divides by gyro rotation)*

### Stage 3b — Verify before building on it

- [ ] **8b. Odometry accuracy check.** Drive a measured 5 m straight, a 2 m box without
      rotating, and 10 spins in place. Compare `Odometry/Robot` to reality each time.
      Nothing in the code checks gear ratio, wheel radius or module positions — this is the
      only thing that catches them, and they compound into every auto and every vision fusion
      downstream. See the characterization doc § Step 0b for what each failure mode points at
- [ ] Record the three results in `docs/robot-spec.md` so later drift is distinguishable
      from a new problem

### Stage 4 — Feedforward and feedback

- [ ] **9. Run drive FF characterization** → `kS` / `kV` into `TunerConstants.driveGains`
      *(output is amps; no conversion needed)*
- [ ] **10.** Measure drive `kA` separately if you rely on path following — the FF routine
      has no acceleration term and does not produce it
- [ ] **11.** Tune drive `kP` — only enough to correct what feedforward misses. Leave
      `kI = 0`
- [ ] **12.** Tune steer `kP` / `kD` / `kS` manually — there is **no** built-in steer
      characterization routine

### Stage 5 — Envelope (AFTER characterization, not before)

- [ ] **13. Measure slip current** on competition carpet, robot braced against a wall, ramping
      torque current until wheels break traction → `kSlipCurrent`
      *(this also sets the stator limit and the torque-current clamp)*
- [ ] **14. Measure top speed** on a long straight with a full battery; take the sustained
      plateau, not the peak sample → `kSpeedAt12Volts`
      *(measure what the robot actually does — 2026 was configured 4.0 m/s and did ~3.8)*

### Stage 6 — Path following

- [ ] **15.** Measure the robot's real top speed and acceleration → BLine Web Path Defaults and
      `src/main/deploy/autos/config.json` (the shipped values are BLine Web defaults, not measured)
- [ ] **16.** Tune the BLine follower (`TRANSLATION_KP`, `ROTATION_KP`, `CROSS_TRACK_KP` in
      `BLineAutos.java`; cross-track starts at 0.2) and
      the drive-to-pose controller and FF radii (`driveController`, `DRIVE_TO_POSE_FF_*_RADIUS_METERS` in
      `DriveCommands`) — teleop alignment depends on the latter
- [ ] **17.** Re-tune `angleController` (heading kP/kD) in `DriveCommands` for the new chassis

- [ ] Record every measured value, the date, the battery voltage and the surface in
      `docs/robot-spec.md`. These numbers are not portable between surfaces
- [ ] Commit the gains with a message saying what was measured and how

## Mechanism Subsystems

For each mechanism, **first pick the scaffold** in `template/src/` — the choice sets the control
request, neutral mode, gravity type, motion profile, sim model and units, and carrying a value
across scaffolds is how an arm ends up with up to 30x the acceleration it should have:

- [ ] It spins, and only speed matters → `exampleRoller`
- [ ] It pivots to an angle → `exampleArm`
- [ ] It travels in a line → `exampleLift`

Then, for each mechanism:

- [ ] `subsystems/myMechanism/io/MyMechanismIO.java`
- [ ] `subsystems/myMechanism/io/MyMechanismIOReal.java` — claims every CAN ID with `CanIdRegistry`
- [ ] `subsystems/myMechanism/io/MyMechanismIOSim.java`
- [ ] `subsystems/myMechanism/MyMechanism.java`
- [ ] `subsystems/myMechanism/MyMechanismConstants.java`
- [ ] `subsystems/myMechanism/MyMechanismVisualizer.java` — position mechanisms only
- [ ] `commands/MyMechanismCommands.java`
- [ ] Wire real/sim/replay in `RobotContainer` — all three branches
- [ ] Confirm `Logger.processInputs()` is called in `periodic()`
- [ ] Confirm `Robot.batteryLogger.reportCurrentUsage()` is called in `periodic()`, with supply
      current
- [ ] Register a `FaultMonitor` disconnect condition per device, so a device that drops off the
      bus, reboots mid-match or overheats reaches the pit rather than only the log
- [ ] If it has no absolute encoder, run its zeroing command (`ExampleLiftCommands.zero()` in the
      scaffold) before trusting any reported position
- [ ] Add stator-current jam detection if the mechanism can stall — uncomment the block in
      `ExampleRoller` and fill in thresholds measured from a real jam
- [ ] Sensors and lights it owns come from `frc/lib/device` (see `docs/devices.md`): IDs in
      `Constants.CanIds` / `Constants.DioPorts`, LaserCAN IDs set in **GrappleHook** (not Tuner X),
      and the owner's `periodic()` calls each device's `periodic()`
- [ ] Verify the logs appear in AdvantageScope

## Simulation Readiness

- [ ] **TODO — Vision sim.** Measure the camera mounts and fill in the identity
      `robotToCameraN` transforms in `VisionConstants`. Update `FieldConstants.aprilTagLayout`
      from the 2026 AprilTag field to the 2027 layout. Vision-sim results are only meaningful
      for the 2027 robot once both are done.
- [ ] **TODO — Chassis sim.** The `RobotContainer` SIM branch uses `new GyroIO() {}`, so there is
      no simulated gyro. Restore full-chassis physics and gyro simulation once maple-sim ships
      a 2027 vendordep. See [the deferred maple-sim wiring](deferred/maple-sim/README.md).

## Tuning — Mechanisms and Vision

Drivetrain tuning is the ordered sequence above. This section is everything else.

> Same units rule applies: check each mechanism's `ClosedLoopOutputType`. Under
> `TorqueCurrentFOC` the gains are amps. See
> [docs/characterization-and-tuning.md](../docs/characterization-and-tuning.md) Part 3 for
> the velocity-vs-position recipes.

- [ ] For each closed-loop mechanism, decide **velocity or position control** before tuning
- [ ] Velocity mechanisms: `kS` → `kV` → `kA` → `kP`, in that order. Never start with `kP`
- [ ] Position mechanisms: `kG` (if gravity) → `kS` → `kP` → `kD`. Set `GravityType`
      correctly — `Arm_Cosine` requires zero to be horizontal
- [ ] Use MotionMagic for anything with real inertia or travel; set cruise velocity and
      acceleration deliberately (they are Hard Stop items)
- [ ] `kI = 0` everywhere unless you can explain the windup behavior during a stall
- [ ] Use the [sim gain-sweep harness](GUIDE.md#verify-the-mechanism-scaffolds) for the first
      mechanism you tune with `/pid-tune`. Point it at the mechanism's `IOSim` to measure rise
      time, overshoot and steady-state error for its simulation controller.
- [ ] Build any distance → setpoint interpolation tables against the real field element
- [ ] Validate vision std dev scaling against real AprilTag observations
- [ ] Re-validate the vision rejection thresholds against 2027 logs (they're 2026-derived)
- [ ] Decide on the pose-estimator divergence guard (still open — see GUIDE.md section D)
- [ ] Put every timeout in a constants class; none inline

## Auto

- [ ] Draw the paths in BLine Web and export them to `src/main/deploy/autos/` (never hand-edit
      the JSON)
- [ ] Bind every event trigger with `BLineAutos.bind` **before** any routine is built, and never
      to a command that requires the drive
- [ ] **Time every auto against the auto period** — 2026 overran and truncated the last path
      in every single match
- [ ] Consider rebuilding the auto preview / start-pose check (see `.claude/prompts/new-auto.md`)

## Driver Controls

- [ ] Update button bindings for the new mechanism layout
- [ ] Add a named accessor to `Triggers.java` for each operator function — never construct a
      trigger or a controller in `RobotContainer`
- [ ] Write `docs/driver-controls-card.md` and print it for the drive team
- [ ] Drive practice before the first event, not at it

## First Deploy Of The Season

Run the first-deploy gate in
[.claude/rules/04-build.md](../.claude/rules/04-build.md#first-deploy-of-the-season--extra-gate)
before the robot is enabled for the first time. Short version:

- [ ] `./gradlew build` passes (not just `compileJava`)
- [ ] `TunerConstants` has been regenerated with Tuner X **for this robot**
- [ ] Phoenix Tuner device count matches what the code expects
- [ ] `Constants.currentMode` resolves to `REAL`; `simMode` not left on `REPLAY`
- [ ] Only Utility-mode tuning commands read dashboard values; match commands use compiled setpoints
- [ ] Any gain found during a tuning session has been written back into the constants and
      committed; dashboard values do not survive a reboot
- [ ] USB drive present for logging
- [ ] Working tree clean — `GitDirty` reads "All changes committed"
- [ ] Robot on blocks, hand on disable, for the first enable

## Pre-Competition

- [ ] Fill in `docs/pre-match-checklist.md` with the 2027 mechanism checks and the expected
      Phoenix device count, then **print it for the pit**
- [ ] Update the `Pre-Match Checklist` dashboard string in `Robot.java` to match it
- [ ] Battery logger reporting for every subsystem
- [ ] Check `robotPeriodic` loop timing against the 20 ms budget
- [ ] Smoke test every subsystem on carpet
- [ ] Confirm the AprilTag layout on the coprocessor matches `FieldConstants` (welded vs AndyMark)
- [ ] Confirm `tools/log-sync` still uploads from the pit network at the venue
- [ ] Start a competition change log — every change between matches, with why (see
      `docs/pre-match-checklist.md`)
