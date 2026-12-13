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
import frc.robot.Constants.SuperStructureConstants;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;

import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class SuperStructure {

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

  private final Intake intake;
  private final Elevator elevator;
  private final Arm arm;
  private final Supplier<Pose2d> robotPose;

  private TunableNumberGroup tunableGroup =
      new TunableNumberGroup(SuperStructureConstants.ROOT_TABLE);

  private LoggedTunableNumber stowElevatorHeightInches =
      tunableGroup.build(
          "Elevator/StowHeightInches", ElevatorConstants.HOME_POSITION.in(Units.Inches));
  private LoggedTunableNumber climbPrepElevatorHeightInches =
      tunableGroup.build(
          "Elevator/ClimbPrepHeightInches",
          SuperStructureConstants.ELEVATOR_CLIMB_PREP_HEIGHT.in(Units.Inches));
  private LoggedTunableNumber climbElevatorHeightInches =
      tunableGroup.build(
          "Elevator/ClimbHeightInches",
          SuperStructureConstants.ELEVATOR_CLIMB_HEIGHT.in(Units.Inches));
  private LoggedTunableNumber intakeVelRPM =
      tunableGroup.build(
          "Intake/VelRPM", SuperStructureConstants.INTAKE_VEL.in(Units.RPM));

  private LoggerGroup group = LoggerGroup.build(SuperStructureConstants.ROOT_TABLE);
  private LoggerEntry.Text stateLogger = group.buildString("currentState");

  /** Creates a new SuperStructure. */
  public SuperStructure(Intake intake, Elevator elevator, Arm arm,
      Supplier<Pose2d> robotPose) {
    this.intake = intake;
    this.elevator = elevator;
    this.arm = arm;
    this.robotPose = robotPose;
  }

  public void periodic() {
    switch (state) {
      case Idle:
      intake.setPercentOut(0);
      elevator.setHeight(Units.Inches.of(0));
      arm.setAngle(Rotation2d.kZero);
        break;
      case Intake:
      intake.setVel(Units.RPM.of(3000));
      elevator.setHeight(Units.Inches.of(0));
      arm.setAngle(Rotation2d.kZero);
        break;
      case ScorePrep:
      intake.setPercentOut(0);
      elevator.setHeight(Units.Inches.of(0));
      arm.setAngle(Rotation2d.kZero);
        break;
      case Score:
      intake.setPercentOut(0);
      elevator.setHeight(Units.Inches.of(0));
      arm.setAngle(Rotation2d.kZero);
        break;
      case ClimbPrep:
      intake.setPercentOut(0);
      elevator.setHeight(ElevatorConstants.MAX_HEIGHT);
      arm.setAngle(Rotation2d.kZero);
        break;
      case Climb:
      intake.setPercentOut(0);
      elevator.setHeight(Units.Inches.of(0));
      arm.setAngle(Rotation2d.kZero);
        break;
      case Reverse:
      intake.setVel(Units.RPM.of(-3000));
      elevator.setHeight(Units.Inches.of(0));
      arm.setAngle(Rotation2d.kZero);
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
}
