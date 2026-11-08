package com.team2813.commands;

import com.team2813.util.elevator.Elevator;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import java.util.function.DoubleSupplier;

public class ElevatorManualCommand extends Command {
  DoubleSupplier joystickDoubleSupplier;
  Elevator elevatorToControl;
  Voltage maxVoltage;

  public ElevatorManualCommand(
      DoubleSupplier joystickDoubleSupplier, Elevator elevatorToControl, Voltage maxVoltage) {
    this.joystickDoubleSupplier = joystickDoubleSupplier;
    this.elevatorToControl = elevatorToControl;
    this.maxVoltage = maxVoltage;
    this.addRequirements(elevatorToControl);
  }

  @Override
  public void execute() {
    elevatorToControl.controlMotorsWithVoltage(
        maxVoltage.times(joystickDoubleSupplier.getAsDouble()));
  }
}
