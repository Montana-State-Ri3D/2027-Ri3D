package frc.robot.subsystems.drive;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants;
import java.util.Queue;

/**
 * Module IO implementation for Talon FX drive motor controller, Talon FX turn motor controller, and
 * CANcoder. Configured using a set of module constants from Phoenix.
 *
 * <p>Device configuration and other behaviors not exposed by TunerConstants can be customized here.
 */
public class DriveModuleIONeo implements DriveModuleIO {
  // Hardware objects
  private final SparkMax driveMotor;
  private final SparkMax turnMotor;
  private final RelativeEncoder driveEncoder;
  private final RelativeEncoder turnEncoder;
  private final SparkClosedLoopController driveController;
  private final SparkClosedLoopController turnController;
  private final CANcoder cancoder;

  private final Rotation2d zeroRotation;


  // Timestamp inputs from Phoenix thread
  private final Queue<Double> timestampQueue;

  private final StatusSignal<Angle> turnAbsolutePosition;
  private final Queue<Double> drivePositionQueue;
  private final Queue<Double> turnPositionQueue;

  // Connection debouncers
  private final Debouncer driveConnectedDebounce = new Debouncer(0.5);
  private final Debouncer turnConnectedDebounce = new Debouncer(0.5);

  private final SparkMaxConfig driveConfig;
  private final SparkMaxConfig turnConfig;

  public DriveModuleIONeo(int module, PhoenixOdometryThread thread) {
    zeroRotation = getZeroRotation(module);
    driveMotor = getDriveMotor(module);
    turnMotor = getTurnMotor(module);
    cancoder = getCancoder(module);
    driveEncoder = driveMotor.getEncoder();
    turnEncoder = turnMotor.getEncoder();
    driveController = driveMotor.getClosedLoopController();
    turnController = turnMotor.getClosedLoopController();

    driveConfig = Constants.DriveConstants.DRIVE_MOTOR_BASE_CONFIG(module);
    turnConfig = Constants.DriveConstants.TURN_MOTOR_BASE_CONFIG(module);

    driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    turnMotor.configure(turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // Configure CANCoder
    CANcoderConfiguration cancoderConfig = new CANcoderConfiguration();
    cancoderConfig.MagnetSensor.MagnetOffset = zeroRotation.getRotations();
    cancoder.getConfigurator().apply(cancoderConfig);

    // Create timestamp queue
    timestampQueue = thread.makeTimestampQueue();

    // Create drive status signals
    drivePositionQueue = thread.registerSignal(() -> cancoder.getPosition().getValueAsDouble());

    // Create turn status signals
    turnAbsolutePosition = cancoder.getAbsolutePosition();
    turnPositionQueue = thread.registerSignal(() -> cancoder.getPosition().getValueAsDouble());
  }

  private Rotation2d getZeroRotation(int module) {
    return switch (module) {
      case 0 -> Constants.DriveConstants.FRONT_LEFT_ENCODER_OFFSET;
      case 1 -> Constants.DriveConstants.FRONT_RIGHT_ENCODER_OFFSET;
      case 2 -> Constants.DriveConstants.BACK_LEFT_ENCODER_OFFSET;
      case 3 -> Constants.DriveConstants.BACK_RIGHT_ENCODER_OFFSET;
      default -> new Rotation2d();
    };
  }

  private SparkMax getDriveMotor(int module) {
    return new SparkMax(
        switch (module) {
          case 0 -> Constants.CanIDs.FRONT_LEFT_DRIVE_CAN_ID;
          case 1 -> Constants.CanIDs.FRONT_RIGHT_DRIVE_CAN_ID;
          case 2 -> Constants.CanIDs.BACK_LEFT_DRIVE_CAN_ID;
          case 3 -> Constants.CanIDs.BACK_RIGHT_DRIVE_CAN_ID;
          default -> 0;
        },
        MotorType.kBrushless);
  }

  private SparkMax getTurnMotor(int module) {
    return new SparkMax(
        switch (module) {
          case 0 -> Constants.CanIDs.FRONT_LEFT_TURN_CAN_ID;
          case 1 -> Constants.CanIDs.FRONT_RIGHT_TURN_CAN_ID;
          case 2 -> Constants.CanIDs.BACK_LEFT_TURN_CAN_ID;
          case 3 -> Constants.CanIDs.BACK_RIGHT_TURN_CAN_ID;
          default -> 0;
        },
        MotorType.kBrushless);
  }

  private CANcoder getCancoder(int module) {
    return new CANcoder(
        switch (module) {
          case 0 -> Constants.CanIDs.FRONT_LEFT_ENCODER_CAN_ID;
          case 1 -> Constants.CanIDs.FRONT_RIGHT_ENCODER_CAN_ID;
          case 2 -> Constants.CanIDs.BACK_LEFT_ENCODER_CAN_ID;
          case 3 -> Constants.CanIDs.BACK_RIGHT_ENCODER_CAN_ID;
          default -> 0;
        }
    );
  }

  public void updateInputs(DriveModuleIOInputsAutoLogged inputs) {
    inputs.driveConnected = driveConnectedDebounce.calculate(driveMotor.getBusVoltage() > 0.0);
    inputs.drivePositionRad = driveEncoder.getPosition() * 2 * Math.PI;
    inputs.driveVelocityRadPerSec = driveEncoder.getVelocity() * 2 * Math.PI / 60.0;
    inputs.driveAppliedVolts = driveMotor.getAppliedOutput();
    inputs.driveCurrentAmps = driveMotor.getOutputCurrent();

    inputs.turnConnected = turnConnectedDebounce.calculate(turnMotor.getBusVoltage() > 0.0);
    inputs.turnPosition = Rotation2d.fromRotations(turnEncoder.getPosition());
    inputs.turnVelocityRadPerSec = turnEncoder.getVelocity();
    inputs.turnAppliedVolts = turnMotor.getAppliedOutput();
    inputs.turnCurrentAmps = turnMotor.getOutputCurrent();

    inputs.turnAbsolutePosition = new Rotation2d(turnAbsolutePosition.getValue());

    // Update odometry inputs
    inputs.odometryTimestamps = timestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryDrivePositionsRad = drivePositionQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryTurnPositions = turnPositionQueue.stream()
            .map((Double value) -> Rotation2d.fromRotations(value))
            .toArray(Rotation2d[]::new);
    timestampQueue.clear();
    drivePositionQueue.clear();
    turnPositionQueue.clear();
  }

  @Override
  public void setTurnPosition(Rotation2d angle) {
    turnController.setSetpoint(angle.getRotations(), ControlType.kPosition);
  }

  @Override
  public void setDriveVelocity(AngularVelocity vel) {
      driveController.setSetpoint(vel.in(Units.RPM), ControlType.kVelocity);
  }

  @Override
  public void setDriveVoltage(Voltage volts) {
    driveMotor.setVoltage(volts);
  }

  @Override
  public void updateDriveMotorConfig(double kS, double kV, double kA, double kG, double kP, double kI, double kD){
    driveConfig.closedLoop.feedForward.svag(kS, kV, kA, kG);
    driveConfig.closedLoop.pid(kP, kI, kD);
    driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void updateTurnMotorConfig(double kS, double kV, double kA, double kG, double kP, double kI, double kD){
    turnConfig.closedLoop.feedForward.svag(kS, kV, kA, kG);
    turnConfig.closedLoop.pid(kP, kI, kD);
    turnMotor.configure(turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }
}