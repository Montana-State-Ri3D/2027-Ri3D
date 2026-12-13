package frc.robot.subsystems.intake;

import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;

public class IntakeIOReal implements IntakeIO {

  private final SparkFlex rollers =
      new SparkFlex(Constants.CanIDs.INTAKE_FRONT_ROLLERS_CAN_ID, MotorType.kBrushless);

  private SparkFlexConfig config = IntakeConstants.Rollers.MOTOR_CONFIG();

  private final RelativeEncoder rollersEncoder = rollers.getEncoder();

  @Override
  public void updateInputs(IntakeInputs inputs) {
    inputs.rollersVelocityRPM = rollersEncoder.getVelocity();
    inputs.rollersAppliedOutput = rollers.getAppliedOutput();
    inputs.rollersCurrentAmps = rollers.getOutputCurrent();
    inputs.rollersTempCelsius = rollers.getMotorTemperature();
  }

  @Override
  public void setVoltage(double volts) {
    rollers.setVoltage(volts);
  }

  @Override
  public void setVel(AngularVelocity vel) {
    rollers
        .getClosedLoopController()
        .setReference(
            vel.in(Units.RPM) / IntakeConstants.Rollers.GEAR_RATIO,
            ControlType.kMAXMotionVelocityControl);
  }

  @Override
  public void configRollers(double kV, double kP, double maxAcceleration) {
    config.closedLoop.pidf(kP, 0, 0, kV);
    config.closedLoop.maxMotion.maxAcceleration(maxAcceleration);
    rollers.configure(
        config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public boolean setIdleMode(IdleMode value) {
    config.idleMode(value);
    return rollers.configure(
                config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
            == REVLibError.kOk;
  }
}
