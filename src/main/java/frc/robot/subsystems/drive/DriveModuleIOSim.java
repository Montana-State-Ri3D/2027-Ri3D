package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import frc.lib.teamBSR.GenericMotorSim;
import frc.robot.Constants;
import frc.robot.Constants.DriveConstants;

public class DriveModuleIOSim implements DriveModuleIO {
  private final GenericMotorSim driveMotor =
      new GenericMotorSim(DCMotor.getNEO(1), DriveConstants.DRIVE_GEAR_RATIO, DriveConstants.MOI);
  private final GenericMotorSim turnMotor =
      new GenericMotorSim(DCMotor.getNEO(1), DriveConstants.TURN_GEAR_RATIO, DriveConstants.MOI);
  private final int id;

  public DriveModuleIOSim(int id) {
    this.id = id;
  }

  @Override
  public void updateInputs(DriveModuleIOInputsAutoLogged inputs) {
    driveMotor.update(Constants.defaultPeriod);
    turnMotor.update(Constants.defaultPeriod);

    inputs.driveAppliedVolts = driveMotor.getVoltage();
    inputs.drivePositionRad = driveMotor.getPosition().in(Radians);
    inputs.driveVelocityRadPerSec= driveMotor.getVelocity().in(RadiansPerSecond);
    inputs.driveCurrentAmps = driveMotor.getCurrent().in(Amps);

    inputs.turnAppliedVolts = turnMotor.getVoltage();
    inputs.turnPosition = Rotation2d.fromRadians(turnMotor.getPosition().in(Radians));
    inputs.turnVelocityRadPerSec= turnMotor.getVelocity().in(RadiansPerSecond);
    inputs.turnCurrentAmps = turnMotor.getCurrent().in(Amps);

    inputs.turnAbsolutePosition = Rotation2d.fromRadians(turnMotor.getPosition().in(Radians));
    inputs.odometryTimestamps = new double[] {Timer.getFPGATimestamp()};
    inputs.odometryDrivePositionsRad = new double[] {driveMotor.getPosition().in(Radians)};
    inputs.odometryTurnPositions = new Rotation2d[] {Rotation2d.fromRadians(turnMotor.getPosition().in(Radians))};
  }

  @Override
  public void setDriveVoltage(Voltage volts) {
    Logger.recordOutput(Integer.toString(id) + "isDrivingVoltage", Timer.getFPGATimestamp());
    driveMotor.setVoltage(volts);
  }

  @Override
  public void setDriveVelocity(AngularVelocity vel) {
    Logger.recordOutput(Integer.toString(id) + "isDrivingVelocity", Timer.getFPGATimestamp());
    driveMotor.setVelocity(vel);
  }

  @Override
  public void setTurnVoltage(Voltage volts) {
    Logger.recordOutput(Integer.toString(id) + "isTurningVoltage", Timer.getFPGATimestamp());
    turnMotor.setVoltage(volts);
  }

  @Override
  public void setTurnPosition(Rotation2d angle) {
    Logger.recordOutput(Integer.toString(id) + "isTurningPosition", Timer.getFPGATimestamp());
    turnMotor.setPosition(Angle.ofBaseUnits(angle.getRadians(), Radians));;
  }

  @Override
  public void updateDriveMotorConfig(double kS, double kV, double kA, double kG, double kP, double kI, double kD) {
    driveMotor.setConfig(kP, kI, kD, kV, kG);
  }

  @Override
  public void updateTurnMotorConfig(double kS, double kV, double kA, double kG, double kP, double kI, double kD) {
    turnMotor.setConfig(kP, kI, kD, kV, kG);
  }
}
