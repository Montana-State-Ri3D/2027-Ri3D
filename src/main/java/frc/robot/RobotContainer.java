// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.stateMachines.DriveStateMachine;
import frc.robot.stateMachines.RobotStateMachine;
import frc.robot.subsystems.SuperStructure;
import frc.robot.subsystems.drive.DriveModuleIO;
import frc.robot.subsystems.drive.DriveModuleIONeo;
import frc.robot.subsystems.drive.DriveModuleIOSim;
import frc.robot.subsystems.drive.DriveModules;
import frc.robot.subsystems.drive.PhoenixOdometryThread;
import frc.robot.subsystems.drive.gyro.GyroIO;
import frc.robot.subsystems.drive.gyro.GyroIOPigeon2;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {

  private final RobotStateMachine robotStateMachine;

  private final DriveModules drive;

  private final CommandXboxController controller =
      new CommandXboxController(0); // Driver Controller

  private Command autoCommand = Commands.none();
  private PhoenixOdometryThread thread = new PhoenixOdometryThread();
  private RobotOdometry odometry = new RobotOdometry();

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL: // Real robot, instantiate hardware IO implementations
        drive = new DriveModules(
          new GyroIOPigeon2(thread),
          new DriveModuleIONeo(0, thread),
          new DriveModuleIONeo(1, thread),
          new DriveModuleIONeo(2, thread),
          new DriveModuleIONeo(3, thread),
          thread,
          odometry);
        break;

      case SIM: // Sim robot, instantiate physics sim IO implementations
        drive = new DriveModules(
          new GyroIO() {},
          new DriveModuleIOSim(0),
          new DriveModuleIOSim(1),
          new DriveModuleIOSim(2),
          new DriveModuleIOSim(3),
          thread,
          odometry);
        break;

      default: // Replayed robot, disable IO implementations
        // (Use same number of dummy implementations as the real robot)
        drive = new DriveModules(
          new GyroIO() {},
          new DriveModuleIO() {},
          new DriveModuleIO() {},
          new DriveModuleIO() {},
          new DriveModuleIO() {},
          thread,
          odometry);
        break;
    }

    robotStateMachine = new RobotStateMachine(new DriveStateMachine(drive, odometry, controller), new SuperStructure(odometry::getEstimatedPose2d), odometry);

    // Configure the button bindings
    configureButtonBindings();

    configureAutoChooser();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    drive.setDefaultCommand(Commands.run(() -> {
      drive.setVelocity(
        new ChassisSpeeds(
          controller.getLeftX() * Constants.DriveConstants.MAX_LINEAR_SPEED.in(MetersPerSecond),
          controller.getLeftY() * Constants.DriveConstants.MAX_LINEAR_SPEED.in(MetersPerSecond),
          controller.getRightX() * Constants.DriveConstants.MAX_LINEAR_SPEED.in(MetersPerSecond)
      ));
    }, drive));
    controller.start().onTrue(Commands.runOnce(() -> odometry.setPose(new Pose2d(odometry.getEstimatedPose2d().getTranslation(), Rotation2d.kZero))));
  }

  private void configureAutoChooser() {
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoCommand;
  }

  public void robotPeriodic() {
    robotStateMachine.periodic();

  }

  public void onDisabled() {
    drive.stop();
  }
}
