package com.team2813.util.elevator;

import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;

/**
 * Utility class helpful for generating boilerplate code (simulation, mechanism2D, etc.) for
 * elevator-type subsystems.
 */
public class ElevatorUtil {

  /**
   * @param elevatorConstants The constants for the simulation to inherit.
   * @param elevatorMotorsGearBox The type and number of motors for the simulation to inherit.
   * @param simulateGravity Whether to apply gravity to the elevator (i.e., horizontal extender vs
   *     vertical elevator).
   * @return The constructed elevator sim object which will start at the minimum height constant.
   */
  public static ElevatorSim generateVerticalElevatorSimFromElevatorConstants(
      ElevatorConstants elevatorConstants, DCMotor elevatorMotorsGearBox, boolean simulateGravity) {
    return new ElevatorSim(
        elevatorMotorsGearBox,
        elevatorConstants.getMotorToElevatorGearing().getGearRatio(),
        elevatorConstants.getCarriageWeight().in(Kilograms),
        elevatorConstants.getPulleyRadius().in(Meters),
        elevatorConstants.getMinElevatorHeight().in(Meters),
        elevatorConstants.getMaxElevatorHeight().in(Meters),
        simulateGravity,
        elevatorConstants.getMinElevatorHeight().in(Meters));
  }
}
