package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj.DriverStation;
import frc.lib.team2930.TunableNumberGroup;
import frc.lib.team6328.LoggedTunableNumber;
import frc.robot.Constants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.Mode;
import frc.robot.RobotOdometry;
import frc.robot.RobotOdometry.OdometryObservation;
import frc.robot.subsystems.drive.gyro.GyroIO;
import frc.robot.subsystems.drive.gyro.GyroIOInputsAutoLogged;

import java.util.Optional;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class DriveModules extends SubsystemBase{
  private DriveModule[] modules = new DriveModule[DriveConstants.NUM_MODULES]; // FL, FR, BL, BR

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Alert gyroDisconnectedAlert =
      new Alert("Disconnected gyro, using kinematics as fallback.", AlertType.kError);
  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(DriveConstants.WHEEL_OFFSETS);

  private RobotOdometry odometry;

  private SysIdRoutine sysId;

  private PhoenixOdometryThread thread;

  private static final TunableNumberGroup group = new TunableNumberGroup(DriveConstants.ROOT_TABLE);

  private static LoggedTunableNumber driveTunableS = group.build("drivekS");
  private static LoggedTunableNumber driveTunableV = group.build("drivekV");
  private static LoggedTunableNumber driveTunableA = group.build("drivekA");
  private static LoggedTunableNumber driveTunableG = group.build("drivekG");
  private static LoggedTunableNumber driveTunableP = group.build("drivekP");
  private static LoggedTunableNumber driveTunableI = group.build("drivekI");
  private static LoggedTunableNumber driveTunableD = group.build("drivekD");
  private static LoggedTunableNumber turnTunableS = group.build("turnkS");
  private static LoggedTunableNumber turnTunableV = group.build("turnkV");
  private static LoggedTunableNumber turnTunableA = group.build("turnkA");
  private static LoggedTunableNumber turnTunableG = group.build("turnkG");
  private static LoggedTunableNumber turnTunableP = group.build("turnkP");
  private static LoggedTunableNumber turnTunableI = group.build("turnkI");
  private static LoggedTunableNumber turnTunableD = group.build("turnkD");

  static { // TODO: tune PID
    if (Constants.currentMode == Mode.REAL) {
      driveTunableS.initDefault(0);
      driveTunableV.initDefault(0.005);
      driveTunableA.initDefault(0);
      driveTunableG.initDefault(0);
      driveTunableP.initDefault(0);
      driveTunableI.initDefault(0);
      driveTunableD.initDefault(0);

      turnTunableS.initDefault(0);
      turnTunableV.initDefault(0);
      turnTunableA.initDefault(0);
      turnTunableG.initDefault(0);
      turnTunableP.initDefault(50);
      turnTunableI.initDefault(0);
      turnTunableD.initDefault(0);
    } else {
      driveTunableS.initDefault(0);
      driveTunableV.initDefault(0.09);
      driveTunableA.initDefault(0);
      driveTunableG.initDefault(0);
      driveTunableP.initDefault(0);
      driveTunableI.initDefault(0);
      driveTunableD.initDefault(0);

      turnTunableS.initDefault(0);
      turnTunableV.initDefault(0);
      turnTunableA.initDefault(0);
      turnTunableG.initDefault(0);
      turnTunableP.initDefault(0.001);
      turnTunableI.initDefault(0);
      turnTunableD.initDefault(0);
    }
  }

  public DriveModules(GyroIO gyroIO, DriveModuleIO flModuleIO,
      DriveModuleIO frModuleIO,
      DriveModuleIO blModuleIO,
      DriveModuleIO brModuleIO,
      PhoenixOdometryThread thread,
      RobotOdometry odometry) {
    this.gyroIO = gyroIO;
    modules[0] = new DriveModule(flModuleIO, 0);
    modules[1] = new DriveModule(frModuleIO, 1);
    modules[2] = new DriveModule(blModuleIO, 2);
    modules[3] = new DriveModule(brModuleIO, 3);
    updateConstants();
    this.thread = thread;

    this.odometry = odometry;

    thread.start();
    
    // Configure SysId
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                null,
                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> runCharacterization(voltage.in(Units.Volts)), null, this));
  }

  @Override
  public void periodic() {
    int hc = hashCode();
    if (
      driveTunableV.hasChanged(hc) ||
      driveTunableP.hasChanged(hc) ||
      turnTunableV.hasChanged(hc) ||
      turnTunableP.hasChanged(hc)
    ) updateConstants();

    odometryLock.lock(); // Prevents odometry updates while reading data
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    // Stop moving when disabled
    if (DriverStation.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    updateOdometry();

    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.currentMode != Mode.SIM);
  }

  private void updateOdometry() {
    double[] sampleTimestamps =
        modules[0].getOdometryTimestamps(); // All signals are sampled together
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      // Read wheel positions and deltas from each module
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        Logger.recordOutput("Module Index", moduleIndex);
        Logger.recordOutput(
            "Odometry Position", modules[moduleIndex].getOdometryPositions()[i].distanceMeters);
        Logger.recordOutput("Module Distance Meters", modulePositions[moduleIndex].distanceMeters);
      }

      Optional<Rotation2d> rawGyroRotation;
      // Update gyro angle
      if (gyroInputs.connected) {
        // Use the real gyro angle
        rawGyroRotation = Optional.of(gyroInputs.odometryYawPositions[i]);
      } else {
        rawGyroRotation = Optional.empty();
      }

      odometry.addOdometryObservation(new OdometryObservation(modulePositions, rawGyroRotation, i));
    }
  }


  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
  }


  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  public void setVelocity(ChassisSpeeds speeds) {
    // Calculate module setpoints
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);
    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, Constants.DriveConstants.MAX_LINEAR_SPEED);

    // Log unoptimized setpoints and setpoint speeds
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);

    // Send setpoints to modules
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    // Log optimized setpoints (runSetpoint mutates each state)
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /** Stops the drive. */
  public void stop() {
    setVelocity(new ChassisSpeeds());
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = DriveConstants.WHEEL_OFFSETS[i].getAngle();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Returns the module states (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  private ChassisSpeeds getChassisSpeeds() {
    return kinematics.toChassisSpeeds(getModuleStates());
  }

  private void updateConstants() {
    for(var module : modules) {
      module.updateConstants(
        driveTunableS.get(), driveTunableV.get(), driveTunableA.get(), driveTunableG.get(),
        driveTunableP.get(), driveTunableI.get(), driveTunableD.get(),
        turnTunableS.get(), turnTunableV.get(), turnTunableA.get(), turnTunableG.get(),
        turnTunableP.get(), turnTunableI.get(), turnTunableD.get());
    }
  }
}
