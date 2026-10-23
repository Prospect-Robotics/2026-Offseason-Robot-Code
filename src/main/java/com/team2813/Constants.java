// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package com.team2813;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {

  public static final int CANDLE_ID = 3; // TODO: change when we have the correct CANdle ID

  public static final int MAIN_SHOOTER_MOTOR_ID =
      1; // TODO: change when we have the correct Shooter ID
  public static final int FOLLOWER_SHOOTER_MOTOR_ID =
      2; // TODO: change when we have the correct Shooter ID

  public static final double SIM_TIME_PERIOD = 0.02; // TODO: change b/c its wrong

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
