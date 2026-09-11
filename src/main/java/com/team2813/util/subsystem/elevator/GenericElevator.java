package com.team2813.util.subsystem.elevator;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj2.command.*;
import java.util.function.Supplier;

/**
 * Abstract class that allows reuse of code that exists across all elevators. It defines a generic
 * elevator subsystem but subclasses can change variables as needed. Also has some simple methods
 * for generating some boilerplate code.
 *
 * @param <T> The type of the angle supplier used to specify setpoints for controlling the motor.
 */
public abstract class GenericElevator<T extends Supplier<Angle>> extends SubsystemBase {

  protected TalonFX[] motors;
  protected PositionVoltage leaderMotorPositionalControl;

  protected T elevatorMotorSetpoint;

  protected Angle motionProfilingRotationSetpoint;
  protected AngularVelocity motionProfilingVelocitySetpoint;

  protected final ElevatorConstants elevatorConstants;
  protected final NetworkTable elevatorNetworkTable;

  // Used for motion profiling.
  protected final Timer motionProfilingTimer = new Timer();
  protected final TrapezoidProfile motionProfile;

  protected final BooleanPublisher isMotionProfilingRunningPublisher;

  /**
   * Creates the basic components of an elevator.
   *
   * @param elevatorConstants The constants of the elevator to be used to generate the motion
   *     profiling
   * @param elevatorNetworkTable The network table for which the NetworkTablePublisher should
   *     publish to.
   * @param motors An array of the motors to be control by this subsystem, the first motor will be
   *     considered the "leader."
   * @see com.team2813.util.subsystem.elevator.ElevatorConstants ElevatorConstants
   */
  public GenericElevator(
      ElevatorConstants elevatorConstants, NetworkTable elevatorNetworkTable, TalonFX... motors) {
    this.elevatorConstants = elevatorConstants;
    this.elevatorNetworkTable = elevatorNetworkTable;
    this.motors = motors;

    isMotionProfilingRunningPublisher =
        elevatorNetworkTable
            .getBooleanTopic("/Motion Profiling/Is Motion Profiling Running")
            .publish();

    motionProfile =
        new TrapezoidProfile(
            new TrapezoidProfile.Constraints(
                elevatorConstants.maxElevatorVelocityMP.in(RotationsPerSecond),
                elevatorConstants.maxElevatorAccelerationMP.in(RotationsPerSecondPerSecond)));
  }

  /**
   * Controls the setpoint purely through PID and FF.
   *
   * @param setpoint The supplier for the setpoint that the elevator should reach, it will be
   *     applied to the first motor in the motor array (leader).
   * @return A {@code RunCommand} intended to be used for binding to a Trigger.
   * @see edu.wpi.first.wpilibj2.command.RunCommand
   */
  public Command setSetpointCommand(T setpoint) {
    return new InstantCommand(() -> motors[0].setControl(leaderMotorPositionalControl));
  }

  /**
   * Controls the setpoint via motion profiling, PID, and FF
   *
   * @param setpoint The supplier for the setpoint that the elevator should reach, it will be
   *     applied to the first motor in the motor array (leader).
   * @return A {@code RunCommand} intended to be used for binding to a Trigger.
   * @see edu.wpi.first.wpilibj2.command.RunCommand
   */
  public Command setMotionProfilingSetpointCommand(T setpoint) {
    /*
    Code before the "return startRun" command is run once when the command is first constructed.
    This method acts like a constructor, as the command is stored for further running.
    We initialize the startingState and endingState only so we can update their values in the lambda later.
    Variables that should change should be run in the "start" lambda of the startRun command.
    */

    // The TrapezoidProfile.calculate is a little misleading with its "current" parameter, as it
    // should be called "start" as it is the state of the system at the beginning (and set only
    // once).
    TrapezoidProfile.State startingState =
        new TrapezoidProfile.State(
            motors[0].getPosition().getValue().in(Units.Rotations),
            motors[0].getVelocity().getValue().in(Units.RotationsPerSecond));
    TrapezoidProfile.State endingState =
        new TrapezoidProfile.State(elevatorMotorSetpoint.get().in(Units.Rotations), 0);

    // TODO: the "current" param should actually be updated with each loop
    //  We also dont need the "motionProfilingTimer", rather in ".calculate()" it should be 0.02 sec
    //  (as per cycle).
    return startRun(
            () -> {
              elevatorMotorSetpoint = setpoint;
              motionProfilingTimer.restart();

              // Setting the starting state.
              startingState.position = motors[0].getPosition().getValue().in(Units.Rotations);
              startingState.velocity =
                  motors[0].getVelocity().getValue().in(Units.RotationsPerSecond);

              endingState.position = elevatorMotorSetpoint.get().in(Units.Rotations);
              isMotionProfilingRunningPublisher.accept(true);
            },
            () -> {

              // Units of calculatedPosRots will be in rotations.
              TrapezoidProfile.State calculatedPosRots =
                  motionProfile.calculate(motionProfilingTimer.get(), startingState, endingState);

              motionProfilingRotationSetpoint = Rotations.of(calculatedPosRots.position);
              motionProfilingVelocitySetpoint = RotationsPerSecond.of(calculatedPosRots.velocity);

              // Default unit for .withPosition() and .withVelocity() is rotations.
              motors[0].setControl(
                  leaderMotorPositionalControl
                      .withPosition(calculatedPosRots.position)
                      .withVelocity(calculatedPosRots.velocity));
            })
        .until(() -> motionProfile.isFinished(motionProfilingTimer.get()))
        .finallyDo(() -> isMotionProfilingRunningPublisher.accept(false));
  }

  /**
   * @param elevatorConstants The constants for the simulation to inherit.
   * @param elevatorMotorsGearBox The type and number of motors for the simulation to inherit.
   * @param simulateGravity Whether to apply gravity to the elevator (i.e., horizontal extender vs
   *     vertical elevator).
   * @return The constructed elevator sim object which will start at the minimum height constant.
   */
  public static ElevatorSim generateElevatorSimFromElevatorConstants(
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
