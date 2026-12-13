package frc.robot.subsystems.intake;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.lib.teamBSR.GenericMotorSim;
import frc.robot.Constants;
import frc.robot.Constants.IntakeConstants;

public class IntakeIOSim implements IntakeIO {

  private final GenericMotorSim rollers =
      new GenericMotorSim(
          DCMotor.getNEO(1),
          IntakeConstants.Rollers.GEAR_RATIO,
          IntakeConstants.Rollers.MOI);

  @Override
  public void updateInputs(IntakeInputs inputs) {
    rollers.update(Constants.defaultPeriod);
    inputs.rollersVelocityRPM =
        rollers.getVelocity().in(Units.RPM) * IntakeConstants.Rollers.GEAR_RATIO;
    inputs.rollersAppliedOutput = rollers.getVoltage();
    inputs.rollersCurrentAmps = rollers.getCurrent().in(Units.Amp);
  }

  @Override
  public void setVoltage(double volts) {
    rollers.setVoltage(Units.Volts.of(volts));
  }

  @Override
  public void setVel(AngularVelocity vel) {
    rollers.setVelocity(vel.div(IntakeConstants.Rollers.GEAR_RATIO));
  }

  @Override
  public void configRollers(double kV, double kP, double maxAcceleration) {
    rollers.setConfig(kP, 0, 0, kV, 0);
  }

  @Override
  public boolean setIdleMode(IdleMode value) {
    return true;
  }
}
