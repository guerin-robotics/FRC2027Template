// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.util.Alert;

public class Module {
  private final ModuleIO io;
  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private final int index;
  private final SwerveModuleConstants<
          TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
      constants;

  private final Alert driveDisconnectedAlert;
  private final Alert turnDisconnectedAlert;
  private final Alert turnEncoderDisconnectedAlert;
  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

  public Module(
      ModuleIO io,
      int index,
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          constants) {
    this.io = io;
    this.index = index;
    this.constants = constants;
    driveDisconnectedAlert =
        new Alert(
            "Disconnected drive motor on module " + Integer.toString(index) + ".",
            "Disconnected drive motor on module " + Integer.toString(index) + ".",
            Alert.Level.HIGH);
    turnDisconnectedAlert =
        new Alert(
            "Disconnected turn motor on module " + Integer.toString(index) + ".",
            "Disconnected turn motor on module " + Integer.toString(index) + ".",
            Alert.Level.HIGH);
    turnEncoderDisconnectedAlert =
        new Alert(
            "Disconnected turn encoder on module " + Integer.toString(index) + ".",
            "Disconnected turn encoder on module " + Integer.toString(index) + ".",
            Alert.Level.HIGH);
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive/Module" + Integer.toString(index), inputs);

    // Calculate positions for odometry
    int sampleCount = inputs.odometryTimestamps.length; // All signals are sampled together
    odometryPositions = new SwerveModulePosition[sampleCount];
    for (int i = 0; i < sampleCount; i++) {
      double positionMeters = inputs.odometryDrivePositionsRad[i] * constants.WheelRadius;
      Rotation2d angle = inputs.odometryTurnPositions[i];
      odometryPositions[i] = new SwerveModulePosition(positionMeters, angle);
    }

    // Update alerts
    driveDisconnectedAlert.set(!inputs.driveConnected);
    turnDisconnectedAlert.set(!inputs.turnConnected);
    turnEncoderDisconnectedAlert.set(!inputs.turnEncoderConnected);
  }

  /**
   * Runs the module with the specified setpoint state.
   *
   * @return the optimized state that was applied. 2027 states are immutable ({@code optimize} and
   *     {@code cosineScale} return new objects), so the caller logs this rather than its input.
   */
  public SwerveModuleVelocity runSetpoint(SwerveModuleVelocity requested) {
    // Optimize velocity setpoint
    SwerveModuleVelocity state = requested.optimize(getAngle()).cosineScale(inputs.turnPosition);

    // Apply setpoints
    io.setDriveVelocity(state.velocity / constants.WheelRadius);
    io.setTurnPosition(state.angle);
    return state;
  }

  /** Runs the module with the specified output while controlling to zero degrees. */
  public void runCharacterization(double output) {
    io.setDriveOpenLoop(output);
    io.setTurnPosition(Rotation2d.ZERO);
  }

  /** Sets the drive motor neutral mode. */
  public void setDriveBrakeMode(boolean brake) {
    io.setDriveBrakeMode(brake);
  }

  /** Disables all outputs to motors. */
  public void stop() {
    io.setDriveOpenLoop(0.0);
    io.setTurnOpenLoop(0.0);
  }

  /** Returns the current turn angle of the module. */
  public Rotation2d getAngle() {
    return inputs.turnPosition;
  }

  /** Returns the current drive position of the module in meters. */
  public double getPositionMeters() {
    return inputs.drivePositionRad * constants.WheelRadius;
  }

  /** Returns the current drive velocity of the module in meters per second. */
  public double getVelocityMetersPerSec() {
    return inputs.driveVelocityRadPerSec * constants.WheelRadius;
  }

  /** Returns the module position (turn angle and drive position). */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(getPositionMeters(), getAngle());
  }

  /** Returns the module state (turn angle and drive velocity). */
  public SwerveModuleVelocity getState() {
    return new SwerveModuleVelocity(getVelocityMetersPerSec(), getAngle());
  }

  /** Returns the module positions received this cycle. */
  public SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  /** Returns the timestamps of the samples received this cycle. */
  public double[] getOdometryTimestamps() {
    return inputs.odometryTimestamps;
  }

  /** Returns the module position in radians. */
  public double getWheelRadiusCharacterizationPosition() {
    return inputs.drivePositionRad;
  }

  /** Returns the module velocity in rotations/sec (Phoenix native units). */
  public double getFFCharacterizationVelocity() {
    return UnitConversions.radiansToRotations(inputs.driveVelocityRadPerSec);
  }

  /**
   * Returns the drive motor STATOR current in amps — current through the windings. Use this for
   * stall and heating, NOT for battery power.
   */
  public double getDriveStatorCurrentAmps() {
    return inputs.driveCurrentAmps;
  }

  /**
   * Returns the drive motor SUPPLY current in amps — current drawn from the battery. This is the
   * one that belongs in power and brownout math.
   */
  public double getDriveSupplyCurrentAmps() {
    return inputs.driveSupplyCurrentAmps;
  }

  /** Returns the turn motor STATOR current in amps. See {@link #getDriveStatorCurrentAmps()}. */
  public double getTurnStatorCurrentAmps() {
    return inputs.turnCurrentAmps;
  }

  /** Returns the turn motor SUPPLY current in amps. See {@link #getDriveSupplyCurrentAmps()}. */
  public double getTurnSupplyCurrentAmps() {
    return inputs.turnSupplyCurrentAmps;
  }

  /** Returns the drive motor temperature in Celsius. Krakens thermally throttle when hot. */
  public double getDriveTempCelsius() {
    return inputs.driveTempCelsius;
  }

  /** Returns the turn motor temperature in Celsius. */
  public double getTurnTempCelsius() {
    return inputs.turnTempCelsius;
  }

  /**
   * True if either motor on this module has latched any sticky fault.
   *
   * <p>Sticky faults persist until explicitly cleared, so this stays true for the rest of the power
   * cycle once something goes wrong. That is the point — it means a fault that lasted 200 ms at 47
   * s into a match is still visible in the pit afterward.
   */
  public boolean hasStickyFault() {
    return inputs.driveStickyBootDuringEnable
        || inputs.driveStickyUndervoltage
        || inputs.driveStickyOverTemp
        || inputs.driveStickyHardwareFault
        || inputs.turnStickyBootDuringEnable
        || inputs.turnStickyUndervoltage
        || inputs.turnStickyOverTemp
        || inputs.turnStickyHardwareFault;
  }
}
