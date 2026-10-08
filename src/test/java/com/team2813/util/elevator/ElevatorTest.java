package com.team2813.util.elevator;

import static edu.wpi.first.units.Units.*;

import com.team2813.util.GearRatio;
import com.team2813.util.subsystem.elevator.ElevatorConstants;
import edu.wpi.first.math.system.plant.DCMotor;

public class ElevatorTest {
  private static final ElevatorConstants VERTICAL_ELEVATOR_CONSTANTS =
      new ElevatorConstants(
          Meters.of(2),
          Meters.of(0),
          Meters.of(0.05),
          new GearRatio(1, 1),
          Kilograms.of(1),
          DCMotor.getKrakenX60(2),
          true,
          RotationsPerSecond.of(0),
          RotationsPerSecondPerSecond.of(0));
}
