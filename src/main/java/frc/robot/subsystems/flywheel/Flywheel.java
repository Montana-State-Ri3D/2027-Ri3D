package frc.robot.subsystems.flywheel;


import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Flywheel extends SubsystemBase{
    private final FlywheelIO io;
    private final FlywheelInputsAutoLogged inputs = new FlywheelInputsAutoLogged();
    public Flywheel (FlywheelIO io){
        this.io = io;
    }
@Override
public void periodic(){
    io.updateInputs(inputs);
    Logger.processInputs("Flywheel Example", inputs);
}
public void setVoltage(double volts){
    io.setVoltage(volts);
}
}