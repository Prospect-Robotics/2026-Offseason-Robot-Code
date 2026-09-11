package com.team2813.util.motor;

import com.ctre.phoenix6.hardware.TalonFX;

/**
 * Class that handles a collection of follower TalonFX motors following one leader TalonFX motor.
 *
 * <p>This class is intended to allow "generic subsystems" to have a (theroretically) unlimited
 * amount of motors (the followers), while only needing to control a finite (one; the leader)
 * motors.
 *
 * @see <a
 *     href=https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/controls/Follower.html>Followers
 *     in Phoenix 6.</a>
 * @see <a
 *     href=https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/api-usage/signal-logging.html>For
 *     finding logs of the motors.</a>
 */
public class LeaderFollowerTalonFXTalonFXMotorCollection implements TalonFXMotorCollection {
  private final TalonFX leaderMotor;
  private final TalonFX[] followerMotors;

  private final int followerMotorsLength;

  /**
   * Note that the control request should be preconfigured for each motor before the motors are
   * passed here.
   *
   * @param leaderMotor The leader motor.
   * @param followerMotors A varargs of all the follower motors. The order they are passed in
   *     affects what {@link #getFollowerMotorFromIndex(int)} returns.
   */
  public LeaderFollowerTalonFXTalonFXMotorCollection(
      TalonFX leaderMotor, TalonFX... followerMotors) {
    this.leaderMotor = leaderMotor;
    this.followerMotors = followerMotors;

    followerMotorsLength = followerMotors.length;
  }

  /**
   * Useful for getting the motor to control it or to log it.
   *
   * @return The leader motor.
   */
  public TalonFX getLeaderMotor() {
    return leaderMotor;
  }

  /**
   * Useful for getting the followers to reassign control (not recommended), or for logging.
   *
   * @return An array of the follower motors.
   */
  public TalonFX[] getFollowerMotors() {
    return followerMotors;
  }

  /**
   * This method can return an individual motor while also verifying the index exists to prevent an
   * unchecked exception from occurring.
   *
   * @param index The index of the motor in the {@code followerMotors} to attempt to return.
   * @return The follower motor at the given index.
   * @throws IndexOutOfBoundsException If the index is greater than the maximum index of the {@code
   *     followerMotors} array, or less than 0.
   */
  public TalonFX getFollowerMotorFromIndex(int index) throws IndexOutOfBoundsException {
    if (index < 0) {
      throw new IndexOutOfBoundsException(
          "The index (" + index + ") of \"followerMotors\" cannot be less than 0");
    } else if (index >= followerMotorsLength - 1) {
      throw new IndexOutOfBoundsException(
          "The index ("
              + index
              + ") of \"followerMotors\" cannot be greater than "
              + (followerMotorsLength - 1));
    } else {
      return followerMotors[index];
    }
  }

  /**
   * @return A combined array of both leaders and followers, where the leader motor is at index 0.
   */
  @Override
  public TalonFX[] getMotors() {
    // Plus one for the extra leader motor
    TalonFX[] motors = new TalonFX[followerMotorsLength + 1];

    // Copy the followers into the new array, shifting them left to make space for the leader at
    // index 0.
    System.arraycopy(followerMotors, 0, motors, 1, followerMotorsLength);
    motors[0] = leaderMotor;

    return motors;
  }
}
