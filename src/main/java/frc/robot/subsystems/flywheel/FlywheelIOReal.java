package frc.robot.subsystems.flywheel;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import frc.robot.Constants;
public class FlywheelIOReal implements FlywheelIO{
   private final SparkMax motor =
      new SparkMax(Constants.CanIDs.INTAKE_EXTENDER_CAN_ID, MotorType.kBrushless);
    private final RelativeEncoder encoder = motor.getEncoder();
    @Override
    public void updateInputs(FlywheelInputs inputs) {
        inputs.flyWheelVelocity = encoder.getVelocity();
    }
    @Override    
    public void setVoltage(double volts) {
            motor.setVoltage(volts);
    }
   
    }
