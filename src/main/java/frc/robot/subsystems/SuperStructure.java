// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.team2930.GeometryUtil;
import frc.lib.team2930.LoggerEntry;
import frc.lib.team2930.LoggerGroup;
import frc.lib.team2930.TunableNumberGroup;
import frc.lib.team6328.LoggedTunableNumber;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.SuperStructureConstants;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class SuperStructure extends SubsystemBase {

  public enum StructureState {
    Idle,
    Intake,
    ScorePrep,
    Score,
    ClimbPrep,
    Climb,
    Reverse
  }

  private StructureState state = StructureState.Idle;

  private final Supplier<Pose2d> robotPose;

  private TunableNumberGroup tunableGroup =
      new TunableNumberGroup(SuperStructureConstants.ROOT_TABLE);

  private LoggedTunableNumber stowElevatorHeightInches =
      tunableGroup.build(
          "Elevator/StowHeightInches", ElevatorConstants.HOME_POSITION.in(Units.Inches));
  private LoggedTunableNumber elevatorServoActuatedPos =
      tunableGroup.build(
          "Elevator/Servo/ActuatedPos", SuperStructureConstants.ELEVATOR_SERVO_ACTUATED_POS);
  private LoggedTunableNumber elevatorServoUnactuatedPos =
      tunableGroup.build(
          "Elevator/Servo/UnActuatedPos", SuperStructureConstants.ELEVATOR_SERVO_UNACTUATED_POS);
  private LoggedTunableNumber climbPrepElevatorHeightInches =
      tunableGroup.build(
          "Elevator/ClimbPrepHeightInches",
          SuperStructureConstants.ELEVATOR_CLIMB_PREP_HEIGHT.in(Units.Inches));
  private LoggedTunableNumber climbElevatorHeightInches =
      tunableGroup.build(
          "Elevator/ClimbHeightInches",
          SuperStructureConstants.ELEVATOR_CLIMB_HEIGHT.in(Units.Inches));
  private LoggedTunableNumber intakeFrontVelRPM =
      tunableGroup.build(
          "Intake/FrontVelRPM", SuperStructureConstants.INTAKE_FRONT_VEL.in(Units.RPM));
  private LoggedTunableNumber intakeBackVelRPM =
      tunableGroup.build(
          "Intake/BackVelRPM", SuperStructureConstants.INTAKE_BACK_VEL.in(Units.RPM));
  private LoggedTunableNumber shooterVelRPM =
      tunableGroup.build("Shooter/VelRPM", SuperStructureConstants.SHOOTER_VEL.in(Units.RPM));
  private LoggedTunableNumber hopperVelRPM =
      tunableGroup.build("Hopper/VelRPM", SuperStructureConstants.SHOOTER_VEL.in(Units.RPM));

  private LoggerGroup group = LoggerGroup.build(SuperStructureConstants.ROOT_TABLE);
  private LoggerEntry.Text stateLogger = group.buildString("currentState");

  private InterpolatingDoubleTreeMap shootingInterpolator =
      ShooterConstants.SHOOTING_INTERPOLATOR();

  /** Creates a new SuperStructure. */
  public SuperStructure(
      Supplier<Pose2d> robotPose) {
    this.robotPose = robotPose;
  }

  @Override
  public void periodic() {
    switch (state) {
      case Idle:
        break;
      case Intake:
        break;
      case ScorePrep:
        break;
      case Score:
        break;
      case Climb:
        break;
      case Reverse:
        break;
      default:
        break;
    }
    Logger.recordOutput(
        "Dist",
        GeometryUtil.getDist(
            robotPose.get().getTranslation(), FieldConstants.HUB_TRANSLATION_BLUE));
    stateLogger.info(state.name());
  }

  public void setState(StructureState state) {
    this.state = state;
  }

  private AngularVelocity getOptimalShooterVel() {
    return Units.RPM.of(
        shootingInterpolator.get(
            GeometryUtil.getDist(
                robotPose.get().getTranslation(), FieldConstants.HUB_TRANSLATION_BLUE)));
  }
}
