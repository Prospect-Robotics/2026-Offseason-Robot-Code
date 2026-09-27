package com.team2813.util.subsystem.newelevator;

import com.team2813.util.GearRatio;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Mass;

/** A class used to store the most frequent variables/constants used in an elevator subsystem. */
public class ElevatorConstants {
  // Note that all of these classes have immutable fields/are immutable (including GearRatio),
  //  and are protected in case a subclass wishes to change them.

  // Standard Constants
  /** The maximum height the elevator can achieve. */
  protected Distance maxElevatorHeight;

  /** The minimum height the elevator can achieve. */
  protected Distance minElevatorHeight;

  /** The radius of the drum/pully that drives the elevator. */
  protected Distance pulleyRadius;

  /** The gear ratio of the gear that drives the pully to the gear driven by the motor. */
  protected GearRatio motorToElevatorGearing;

  /** The weight of the elevator's carriage, can be measured from the CAD or empirically. */
  protected Mass carriageWeight;

  // Constants for Simulation
  /**
   * The type and number of motors used in the elevator's gearbox.
   */
  protected DCMotor elevatorMotorGearbox;

  /**
   * If gravity matters for the elevator, (i.e. horizontal vs vertical elevator).
   */
  protected boolean gravityApplicable;

  // Constants for Motion Profiling
  /** The maximum allowed angular velocity of the motor. */
  protected AngularVelocity maxElevatorVelocityMP;

  /** The maximum allowed angular acceleration of the motor. */
  protected AngularAcceleration maxElevatorAccelerationMP;

  /**
   * @param maxElevatorHeight The maximum height the elevator can achieve.
   * @param pulleyRadius The radius of the drum/pully that drives the elevator.
   * @param motorToElevatorGearing The gear ratio of the gear that drives the pully to the gear
   *     driven by the motor.
   * @param carriageWeight The weight of the elevator's carriage, can be measured from the CAD or
   *     empirically.
   * @param maxElevatorVelocityMP The maximum allowed angular velocity of the motor.
   * @param maxElevatorAccelerationMP The maximum allowed angular acceleration of the motor.
   */
  public ElevatorConstants(
      Distance maxElevatorHeight,
      Distance minElevatorHeight,
      Distance pulleyRadius,
      GearRatio motorToElevatorGearing,
      Mass carriageWeight,
      DCMotor elevatorMotorGearbox,
      boolean gravityApplicable,
      AngularVelocity maxElevatorVelocityMP,
      AngularAcceleration maxElevatorAccelerationMP) {
    this.maxElevatorHeight = maxElevatorHeight;
    this.minElevatorHeight = minElevatorHeight;
    this.pulleyRadius = pulleyRadius;
    this.motorToElevatorGearing = motorToElevatorGearing;
    this.carriageWeight = carriageWeight;
    this.elevatorMotorGearbox = elevatorMotorGearbox;
    this.gravityApplicable = gravityApplicable;
    this.maxElevatorVelocityMP = maxElevatorVelocityMP;
    this.maxElevatorAccelerationMP = maxElevatorAccelerationMP;
  }

  // Getters
  /**
   * @return The maximum height the elevator can achieve.
   */
  public Distance getMaxElevatorHeight() {
    return maxElevatorHeight;
  }

  /**
   * @return The maximum height the elevator can achieve.
   */
  public Distance getMinElevatorHeight() {
    return minElevatorHeight;
  }

  /**
   * @return The radius of the drum/pully that drives the elevator.
   */
  public Distance getPulleyRadius() {
    return pulleyRadius;
  }

  /**
   * @return The gear ratio of the gear that drives the pully to the gear driven by the motor.
   */
  public GearRatio getMotorToElevatorGearing() {
    return motorToElevatorGearing;
  }

  /**
   * @return The weight of the elevator's carriage, can be measured from the CAD or empirically.
   */
  public Mass getCarriageWeight() {
    return carriageWeight;
  }

  /**
   * The type and number of motors used in the elevator's gearbox.
   */
  public DCMotor getElevatorMotorGearbox() {
    return elevatorMotorGearbox;
  }

  /**
   * If gravity matters for the elevator, (i.e. horizontal vs vertical elevator).
   */
  public boolean getGravityApplicable() {
    return gravityApplicable;
  }

  /**
   * @return The maximum allowed angular velocity of the motor.
   */
  public AngularVelocity getMaxElevatorVelocityMP() {
    return maxElevatorVelocityMP;
  }

  /**
   * @return The maximum allowed angular acceleration of the motor.
   */
  public AngularAcceleration getMaxElevatorAccelerationMP() {
    return maxElevatorAccelerationMP;
  }
}
