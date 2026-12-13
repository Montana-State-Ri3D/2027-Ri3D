package frc.robot.subsystems.intake;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.units.measure.AngularVelocity;
import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {
  /** Contains all of the input data received from hardware. */
  @AutoLog
  class IntakeInputs {
    public double rollersVelocityRPM;
    public double rollersAppliedOutput;
    public double rollersCurrentAmps;
    public double rollersTempCelsius;
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(IntakeInputs inputs) {}

  public default void setVoltage(double volts) {}

  public default void setFrontVel(AngularVelocity angle) {}

  public default void configRollers(double kV, double kP, double maxAcceleration) {}

  public default boolean setIdleMode(IdleMode value) {
    return false;
  }
}
