package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

public interface DriveModuleIO {
  @AutoLog
  public static class DriveModuleIOInputs {
    public int moduleNumber = 0;

    public boolean driveConnected = false;
    public double drivePositionRad = 0.0;
    public double driveVelocityRadPerSec = 0.0;
    public double driveAppliedVolts = 0.0;
    public double driveCurrentAmps = 0.0;

    public boolean turnConnected = false;
    public Rotation2d turnPosition = Rotation2d.fromDegrees(0);
    public double turnVelocityRadPerSec = 0.0;
    public double turnAppliedVolts = 0.0;
    public double turnCurrentAmps = 0.0;

    public boolean encoderConnected = false;
    public Rotation2d turnAbsolutePosition = Rotation2d.kZero;

    public double[] odometryTimestamps = new double[] {};
    public double[] odometryDrivePositionsRad = new double[] {};
    public Rotation2d[] odometryTurnPositions = new Rotation2d[] {};
  }

  public default void updateInputs(DriveModuleIOInputsAutoLogged inputs) {}

  public default void setDriveVoltage(Voltage volts) {}

  public default void setDriveVelocity(AngularVelocity vel) {}

  public default void setTurnVoltage(Voltage volts) {}

  public default void setTurnPosition(Rotation2d angle) {}

  public default void updateDriveMotorConfig(double kS, double kV, double kA, double kG, double kP, double kI, double kD) {}

  public default void updateTurnMotorConfig(double kS, double kV, double kA, double kG, double kP, double kI, double kD) {}
}
