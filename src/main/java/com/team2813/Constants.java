// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package com.team2813;

import static edu.wpi.first.units.Units.*;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

import com.team2813.util.GearRatio;
import com.team2813.util.elevator.ElevatorConstants;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final int RIGHT_SHOOTER_MOTOR_ID = 16;
  public static final int LEFT_SHOOTER_MOTOR_ID = 17;

  public static final ElevatorConstants VERTICAL_ELEVATOR_CONSTANTS =
      new ElevatorConstants(
          Inches.of(6.75),
          Inches.of(0),
          Inches.of(0.876),
          new GearRatio(8, 1),
          Pounds.of(25),
          DCMotor.getKrakenX60(2),
          true,
          RotationsPerSecond.of(100),
          RotationsPerSecondPerSecond.of(100));

  public static final ElevatorConstants HORIZONTAL_SHOTBLOCKER_CONSTANTS =
      new ElevatorConstants(
          Inches.of(12.25),
          Inches.of(0),
          Inches.of(0.6),
          new GearRatio(42, 12),
          Pounds.of(7),
          DCMotor.getKrakenX44(1),
          false,
          RotationsPerSecond.of(90),
          RotationsPerSecondPerSecond.of(90));

  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }
}
