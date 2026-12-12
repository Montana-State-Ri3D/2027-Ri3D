package frc.robot.stateMachines;

import edu.wpi.first.math.kinematics.Odometry;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.team2930.LoggerEntry;
import frc.lib.team2930.LoggerGroup;
import frc.lib.team2930.StateMachine;
import frc.robot.Robot;
import frc.robot.RobotOdometry;
import frc.robot.stateMachines.DriveStateMachine.DriveState;
import frc.robot.subsystems.SuperStructure;
import frc.robot.subsystems.SuperStructure.StructureState;
import java.util.function.Supplier;

public class RobotStateMachine {
  public enum SuperState {
    Idle,
    Intake,
    Score,
    ClimbPrep,
    Climb,
    AutoIntake,
    ClimbPrepAuto,
    Reverse
  }

  private SuperState prevState = SuperState.Idle;
  private SuperState state = SuperState.Idle;
  private boolean newState;

  private final DriveStateMachine driveStateMachine;
  private final SuperStructure superStructure;
  private final RobotOdometry odometry;

  private StateMachine currentMachine;

  private LoggerGroup group = LoggerGroup.build("SuperStateMachine");
  private LoggerEntry.Text stateLogger = group.buildString("currentState");

  public RobotStateMachine(DriveStateMachine driveStateMachine, SuperStructure superStructure, RobotOdometry odometry) {
    this.driveStateMachine = driveStateMachine;
    this.superStructure = superStructure;
    this.odometry = odometry;
  }

  public void periodic() {
    newState = state != prevState;
    switch (state) {
      case Idle:
        superStructure.setState(StructureState.Idle);
        driveStateMachine.setState(DriveState.Controller);
        break;
      case Intake:
        superStructure.setState(StructureState.Intake);
        driveStateMachine.setState(DriveState.Controller);
        break;
      case Score:
        superStructure.setState(StructureState.Score);
        driveStateMachine.setState(DriveState.Controller);
        break;
      case ClimbPrep:
        superStructure.setState(StructureState.ClimbPrep);
        driveStateMachine.setState(DriveState.Controller);
        break;
      case Climb:
        superStructure.setState(StructureState.Climb);
        driveStateMachine.setState(DriveState.Controller);
        break;
      case AutoIntake:
        superStructure.setState(StructureState.Intake);
        driveStateMachine.setState(DriveState.PathFollow);
        break;
      case ClimbPrepAuto:
        superStructure.setState(StructureState.ClimbPrep);
        driveStateMachine.setState(DriveState.PathFollow);
        break;
      case Reverse:
        superStructure.setState(StructureState.Reverse);
        driveStateMachine.setState(DriveState.Controller);
        break;
      default:
        superStructure.setState(StructureState.Idle);
        driveStateMachine.setState(DriveState.Controller);
        break;
    }
    stateLogger.info(state.name());
    prevState = state;
    driveStateMachine.periodic();
    superStructure.periodic();
  }

  public void setState(SuperState state) {
    this.state = state;
  }

  public SuperState getState() {
    return state;
  }

  public static Command setStateCommand(RobotStateMachine superStateMachine, SuperState state) {
    return Commands.runOnce(() -> superStateMachine.setState(state));
  }
}
