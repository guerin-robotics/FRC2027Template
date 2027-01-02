# Hardware Layout Reference

Source of truth for physical robot hardware. Keep this updated as hardware changes —
in 2026 this table was the fastest way to answer "what is on CAN ID 14?" mid-debug.

> **NEEDS UPDATING FOR THE 2027 ROBOT.**
>
> The swerve section below reflects the values currently in
> `generated/TunerConstants.java`, which were carried over from the **2026** robot.
> They are wrong for any other drivetrain. Regenerate `TunerConstants.java` with CTRE
> Tuner X against the real robot, then rewrite this section to match.
>
> The mechanism, camera, and physical-spec sections are empty on purpose — fill them
> in as devices are assigned. Do not defer this until competition.

---

## CAN Bus: Systemcore `CAN_S2` (drivetrain)

Swerve devices only. The port runs CTRE's experimental CAN FD mode, which needs the `ctre-canfd`
package on the Systemcore, and odometry needs steady timing. Anything else should have a documented reason for being on it.

*IDs, offsets and inversions below are 2026 — replace after running Tuner X. The Pigeon 3 and X44 steer
motors are 2027.*

| CAN ID | Device | Type | Subsystem | Notes |
|---|---|---|---|---|
| 0 | Pigeon 3 | IMU | Drive | Yaw consumed by `PhoenixOdometryThread` |
| 1 | Back Left Drive | TalonFX (Kraken X60) | Drive | Inverted: no |
| 2 | Back Left Steer | TalonFX (Kraken X44) | Drive | Inverted: no |
| 3 | Back Left Encoder | CANcoder | Drive | Offset: −0.373046875 rot |
| 4 | Front Left Drive | TalonFX (Kraken X60) | Drive | Inverted: no |
| 5 | Front Left Steer | TalonFX (Kraken X44) | Drive | Inverted: no |
| 6 | Front Left Encoder | CANcoder | Drive | Offset: +0.139404296875 rot |
| 7 | Front Right Drive | TalonFX (Kraken X60) | Drive | Inverted: yes |
| 8 | Front Right Steer | TalonFX (Kraken X44) | Drive | Inverted: no |
| 9 | Front Right Encoder | CANcoder | Drive | Offset: −0.123779296875 rot |
| 10 | Back Right Drive | TalonFX (Kraken X60) | Drive | Inverted: yes |
| 11 | Back Right Steer | TalonFX (Kraken X44) | Drive | Inverted: no |
| 12 | Back Right Encoder | CANcoder | Drive | Offset: −0.212646484375 rot |

**Encoder offsets are calibration data.** They were produced by physically zeroing each
module and cannot be guessed or derived. Only the Tuner X wizard should change them.

---

## Systemcore mechanism CAN buses

`Constants.CanIds` defines placeholder ports `CAN_S0` (bus A) and `CAN_S1` (bus B).
The scaffolds use bus A. Record each device and its physical port once wiring is confirmed.

| Port | CAN ID | Device | Type | Subsystem |
|---|---|---|---|---|
| | | | | |

---|---|---|---|---|
| | | | | |

Add a row per device as it is wired. Match each entry to a constant in
`Constants.CanIds` with a `// SYSTEMCORE BUS A` or `// SYSTEMCORE BUS B` comment on the line.

---

## Vision Cameras (PhotonVision over NetworkTables)

Names must match the coprocessor config exactly, and transforms are measured from robot
center at floor level to the camera lens.

| Name | Position (X fwd / Y left / Z up) | Facing | Purpose |
|---|---|---|---|
| `camera0` | TODO | TODO | TODO |
| `camera1` | TODO | TODO | TODO |
| `camera2` | TODO | TODO | TODO |
| `camera3` | TODO | TODO | TODO |

Coprocessor: TODO (2026 used an Orange Pi running PhotonVision)

A USB camera plugged into the Systemcore uses `VisionIOLimelight` instead. Its name is fixed by the
port, `limelightsc0` to `limelightsc3`, so record which port each camera is in.

See `docs/VISION_DEBUG_CHECKLIST.md` §5 for the measurement procedure and the sign
conventions — a camera tilted *upward* takes a *negative* pitch.

---

## Swerve Module Geometry

*2026 values — regenerate with Tuner X.*

| Module | X | Y |
|---|---|---|
| Front Left | +11 in | +11 in |
| Front Right | +11 in | −11 in |
| Back Left | −11 in | +11 in |
| Back Right | −11 in | −11 in |

Default module (assumed): Swerve Drive Specialties MK5n, R1 ratio
Drive gear ratio: 7.03125:1
Steer gear ratio: 26.09:1
Wheel radius: 2 in (0.0508 m)
Coupling ratio: 4.5 (drive motor rotations per steer rotation)

Theoretical free speed for this module: a Kraken X60 turns about 5800 RPM under FOC (6000 without),
so wheel speed is `5800 / 7.03125 = 825 RPM`, and with a 2 in wheel (circumference 0.319 m) that is
about **4.4 m/s** (4.5 without FOC). Real top speed is lower; 2026 logs on this drivetrain
plateaued near 3.8 m/s. BLine's `config.json` max velocity is 4.0 m/s, the PathPlanner default and
`TunerConstants.kSpeedAt12Volts`, which is above that plateau: paths should be authored with
headroom. Computed from the numbers above, not a published SDS figure.

---

## Robot Physical Specs (path limits)

BLine paths carry no robot model, so mass, MOI and wheel COF no longer feed the autos. What does is
the tested speed and acceleration ceiling, which goes in BLine Web's Path Defaults and
`src/main/deploy/autos/config.json`. Ceilings above what the robot achieves make paths it cannot
follow, which is hard to distinguish from bad follower gains. The mass, MOI and COF rows are kept
for reference and for any later sim or planning use.

| Property | 2026 value | 2027 value |
|---|---|---|
| Mass | 63.503 kg | TODO — weigh the robot |
| Moment of inertia | 5.162 kg·m² | TODO |
| Wheel COF | 2.225 | TODO |
| Max drive speed at 12 V | 4.0 m/s configured; ~3.8 m/s measured | TODO |

### What BLine uses from the 2026 PathPlanner settings

PathPlanner's `settings.json` held more than BLine can use. Mapped:

| 2026 PathPlanner value | BLine |
|---|---|
| `defaultMaxVel` 4.0, `defaultMaxAccel` 5.75 | `config.json` max velocity 4.0 / acceleration 8.0 (raised from PathPlanner's 5.75 as an experiment) |
| `defaultMaxAngVel` 450, `defaultMaxAngAccel` 1020 | `config.json` max rotation velocity / acceleration |

Not used by BLine, kept above for reference: mass, MOI, wheel COF, track width, wheel radius,
gearing, drive current limit, nominal voltage, module positions. They fed PathPlanner's
feedforward model; BLine has none. PathPlanner's follower gains are not used either: BLine runs its
own defaults (see `docs/autos.md`). BLine Web's robot size and protrusion are set per robot in the
editor and are not recorded here, to keep the template robot-agnostic.

Note from 2026 logs: the robot topped out near 3.8 m/s and was **voltage-saturated, not
current-limited**. Measure the real number rather than trusting the configured one.

---

## Current Limits

The limits in `TunerConstants` were tuned against real 2026 motor heating and brownout
data. Carry them forward as starting points.

| Limit | Shipped value | Note |
|---|---|---|
| Drive supply | 60 A | 2026 raised this from 40 A mid-season: +12% peak accel, but 4× the brownouts |
| Steer stator | 40 A | Also clamps the steer torque-current request in `ModuleIOTalonFX` |
| Steer supply | 40 A | 2026 ran a 60 A stator cap here after seeing 95 A per-module peaks |
| Drive stator / slip | 80 A | `kSlipCurrent` — **must be measured**, see characterization doc § Step 4 |

Values above are what `TunerConstants` ships with today, not measurements for any particular
robot. Verify them against the file rather than trusting this table — if the two disagree,
the file is right and this table is stale.

**Never raise a current limit without stating why the old one was insufficient.**

---

## Electrical

| Item | Notes |
|---|---|
| Log storage | USB drive at `/U/` — must be present for match logs |
| PDH | Powers all subsystems; voltage logged via `BatteryLogger` |
| Systemcore | Main controller; native CAN ports for the drivetrain and mechanisms. No CANivore |

2026 logged 491 brownouts across 23 matches, with the battery sagging to ~6.3 V under a
390 A p95 draw. Track this from the first practice match, not from the first event.

---

## Vendor Library Versions

The Beta 1 toolchain and pinned versions are listed in [2027-migration.md](2027-migration.md).
The build uses the version in `build.gradle` and each library descriptor in `vendordeps/`.
