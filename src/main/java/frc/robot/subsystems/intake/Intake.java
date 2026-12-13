// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.team2930.ControlMode;
import frc.lib.team2930.LoggerEntry;
import frc.lib.team2930.LoggerGroup;
import frc.lib.team2930.TunableNumberGroup;
import frc.lib.team6328.LoggedTunableNumber;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.Mode;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase {
  // Logging

  private static final LoggerGroup logGroup = LoggerGroup.build(IntakeConstants.ROOT_TABLE);

  private static final LoggerEntry.Decimal logTargetVel =
      logGroup.buildDecimal("rollersTargetVelRPM");
  private static final LoggerEntry.EnumValue<ControlMode> logControlMode =
      logGroup.buildEnum("ControlMode");

  // Tunable numbers

  private static final TunableNumberGroup group =
      new TunableNumberGroup(IntakeConstants.ROOT_TABLE);
  private static final TunableNumberGroup rollerGroup = group.subgroup("Rollers");

  private static final LoggedTunableNumber rollerkP = rollerGroup.build("kP");
  private static final LoggedTunableNumber rollerkV = rollerGroup.build("kV");

  private static final LoggedTunableNumber rollerMaxAccelerationConfig =
      rollerGroup.build("MaxAccelerationConfig");

  private static final LoggedTunableNumber rollerTolerance = rollerGroup.build("ToleranceRPM");

  // Motion constants
  // TODO: tune constants
  static {
    if (Constants.currentMode == Mode.SIM) {
      rollerkP.initDefault(0.0);
      rollerkV.initDefault(0.00208);
      rollerMaxAccelerationConfig.initDefault(0.0);
    } else if (Constants.currentMode == Mode.REAL) {
      rollerkP.initDefault(0.0);
      rollerkV.initDefault(0.0002);
      rollerMaxAccelerationConfig.initDefault(1000);
    }
  }

  private final IntakeIO io;
  private final IntakeInputsAutoLogged inputs = new IntakeInputsAutoLogged();

  private AngularVelocity targetVel = Units.RPM.zero();
  private ControlMode controlMode = ControlMode.OPEN_LOOP;

  /** Creates a new IntakeSubsystem. */
  public Intake(IntakeIO io) {
    this.io = io;

    configFrontRollers();

    io.setVoltage(0.0);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(IntakeConstants.ROOT_TABLE, inputs);

    logControlMode.info(controlMode);

    // Updating tunable numbers
    var hc = hashCode();
    if (rollerkP.hasChanged(hc)
        || rollerkV.hasChanged(hc)
        || rollerMaxAccelerationConfig.hasChanged(hc)) configFrontRollers();
  }

  // Setters

  public void setPercentOut(double percent) {
    io.setVoltage(percent);
    controlMode = ControlMode.OPEN_LOOP;
  }

  public void setFrontVel(AngularVelocity vel) {
    io.setFrontVel(vel);
    targetVel = vel;
    logTargetVel.info(targetVel.in(Units.RPM));
    controlMode = ControlMode.CLOSED_LOOP;
  }

  public boolean setIdleMode(IdleMode value) {
    return io.setIdleMode(value);
  }

  private void configFrontRollers() {
    io.configRollers(
        rollerkV.get(), rollerkP.get(), rollerMaxAccelerationConfig.get());
  }

  // Getters

  public boolean isFrontAtTarget() {
    return isFrontAtTarget(targetVel);
  }

  public boolean isFrontAtTarget(AngularVelocity vel) {
    return Math.abs(vel.in(Units.RPM) - inputs.rollersVelocityRPM) <= rollerTolerance.get();
  }

  public Voltage getFrontVoltage() {
    return Units.Volts.of(inputs.rollersAppliedOutput);
  }

  public LinearVelocity getFrontVelocity() {
    return Units.InchesPerSecond.of(inputs.rollersVelocityRPM);
  }
}
