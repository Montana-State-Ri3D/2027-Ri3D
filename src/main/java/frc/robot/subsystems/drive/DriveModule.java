package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.lib.team2930.TunableNumberGroup;
import frc.lib.team6328.LoggedTunableNumber;
import frc.robot.Constants;
import frc.robot.Constants.DriveConstants;

public class DriveModule{
    private final DriveModuleIO io;
    private final int index; // 0 = FL, 1 = FR, 2 = BL, 3 = BR
    private final DriveModuleIOInputsAutoLogged inputs = new DriveModuleIOInputsAutoLogged();

    private final Alert driveDisconnectedAlert;
    private final Alert turnDisconnectedAlert;
    private final Alert turnEncoderDisconnectedAlert;

    private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

    public DriveModule(DriveModuleIO io, int index){
        this.io = io;
        this.index = index;

        driveDisconnectedAlert =
        new Alert(
            "Disconnected drive motor on module " + DriveConstants.MODULE_NAMES[index] + ".",
            AlertType.kError);
        turnDisconnectedAlert =
            new Alert(
                "Disconnected turn motor on module " + DriveConstants.MODULE_NAMES[index] + ".", AlertType.kError);
        turnEncoderDisconnectedAlert =
            new Alert(
                "Disconnected turn encoder on module " + DriveConstants.MODULE_NAMES[index] + ".",
                AlertType.kError);
    }

    public void periodic(){
        io.updateInputs(inputs);
        Logger.processInputs(DriveConstants.ROOT_TABLE + "/Modules/" + DriveConstants.MODULE_NAMES[index], inputs);

        // Calculate positions for odometry
        int sampleCount = inputs.odometryTimestamps.length; // All signals are sampled together
        odometryPositions = new SwerveModulePosition[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            double positionMeters = inputs.odometryDrivePositionsRad[i] * DriveConstants.WHEEL_RAD.in(Units.Meter);
            Rotation2d angle = inputs.odometryTurnPositions[i];
            odometryPositions[i] = new SwerveModulePosition(positionMeters, angle);
        }

        // Update alerts
        driveDisconnectedAlert.set(!inputs.driveConnected);
        turnDisconnectedAlert.set(!inputs.turnConnected);
        turnEncoderDisconnectedAlert.set(!inputs.encoderConnected);
    }

    /** Runs the module with the specified setpoint state. Mutates the state to optimize it. */
    public void runSetpoint(SwerveModuleState state) {
        // Optimize velocity setpoint
        state.optimize(inputs.turnAbsolutePosition);
        state.cosineScale(inputs.turnAbsolutePosition);

        // Apply setpoints
        Logger.recordOutput("TestApply/" + Integer.toString(index), state.speedMetersPerSecond / Constants.DriveConstants.WHEEL_RAD.in(Meters));
        io.setDriveVelocity(AngularVelocity.ofBaseUnits(state.speedMetersPerSecond / Constants.DriveConstants.WHEEL_RAD.in(Meters), RadiansPerSecond));
        io.setTurnPosition(state.angle);
    }

    public void stop(){
        io.setDriveVoltage(Units.Volts.of(0));
        io.setTurnVoltage(Units.Volts.of(0));
    }

    public SwerveModuleState getState(){
        return new SwerveModuleState(inputs.driveVelocityRadPerSec, inputs.turnAbsolutePosition);
    }

    /** Returns the module positions received this cycle. */
    public SwerveModulePosition[] getOdometryPositions() {
        return odometryPositions;
    }

    /** Returns the timestamps of the samples received this cycle. */
    public double[] getOdometryTimestamps() {
        return inputs.odometryTimestamps;
    }

    public void updateConstants(double drivekS, double drivekV, double drivekA, double drivekG, double drivekP, double drivekI, double drivekD, double turnkS, double turnkV, double turnkA, double turnkG, double turnkP, double turnkI, double turnkD) {
        io.updateDriveMotorConfig(drivekS, drivekV, drivekA, drivekG, drivekP, drivekI, drivekD);
        io.updateTurnMotorConfig(turnkS, turnkV, turnkA, turnkG, turnkP, turnkI, turnkD);
    }

      /** Runs the module with the specified output while controlling to zero degrees. */
    public void runCharacterization(double output) {
        io.setDriveVoltage(Units.Volts.of(output));
        io.setTurnPosition(Rotation2d.kZero);
    }
}
