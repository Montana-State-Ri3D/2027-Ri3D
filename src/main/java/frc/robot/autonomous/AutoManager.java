package frc.robot.autonomous;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.team2930.StateMachine;
import frc.lib.team2930.commands.RunStateMachineCommand;
import frc.robot.stateMachines.DriveStateMachine;
import frc.robot.stateMachines.RobotStateMachine;
import frc.robot.subsystems.SuperStructure;
import java.util.function.Supplier;

public class AutoManager {

  public record Auto(String name, Supplier<Command> command) {}

  private final RobotStateMachine stateMachine;
  private final DriveStateMachine drive;
  private final SuperStructure superStructure;

  public AutoManager(RobotStateMachine stateMachine, DriveStateMachine drive, SuperStructure superStructure) {
    this.stateMachine = stateMachine;
    this.drive = drive;
    this.superStructure = superStructure;
  }

  public SendableChooser<Supplier<Command>> getAutos() {
    SendableChooser<Supplier<Command>> autos = new SendableChooser<>();
    autos.setDefaultOption("DoNothing", Commands::none);
    autos.addOption("ABCD", () -> new RunStateMachineCommand(this::auto_ABCD));
    return autos;
  }

  private StateMachine auto_ABCD() {
    return new AutoStateMachine(superStructure, stateMachine, drive);
  }
}
