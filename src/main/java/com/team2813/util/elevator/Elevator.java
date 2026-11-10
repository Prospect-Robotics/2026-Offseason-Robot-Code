package com.team2813.util.elevator;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.team2813.Robot;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Objects;

// TODO: Eventually figure out a way to set up motors in the code here.
/**
 * A generic elevator that allows for resuing logic persistent across all types of elevators
 * (vertical and horizontal).
 */
public class Elevator extends SubsystemBase {
  // Name of the elevator instance, e.g., "Elevator", "Shotblocker", "IntakeExtender", etc.
  private String name;

  // General stuff for the Elevator
  private final ElevatorConstants elevatorConstants;
  private final DoublePublisher[] motorRotationPublishers;
  private final DoublePublisher[] motorVoltagePublishers;
  private final DoublePublisher[] motorVelocityPublishers;
  private final DoublePublisher[] motorSupplyCurrentPublishers;
  private final TalonFX[] motors;
  private TalonFXSimState[] simMotors;
  private final NetworkTable elevatorNetworkTable;

  // General stuff for the Simulation
  private ElevatorSim elevatorSim;
  private final DoublePublisher elevatorHeightPublisher;

  private Mechanism2d elevatorMechanism;
  private MechanismRoot2d elevatorMechanismRoot;
  private MechanismLigament2d elevatorMechanismLigament;

  private Angle currentMotorsSetpoint = Rotations.of(0);
  private DoublePublisher currentMotorsSetpointPublisher;
  private final PositionVoltage motorPositionalControl = new PositionVoltage(0);

  // TODO: Maybe do away with motion profiling because motion magic is better oriented.
  // General stuff for Motion Profiling
  private Angle motionProfilingRotationSetpoint = Rotations.of(0);
  private AngularVelocity motionProfilingVelocitySetpoint = RotationsPerSecond.of(0);

  private final DoublePublisher motionProfilingRotationSetpointPublisher;
  private final DoublePublisher motionProfilingVelocitySetpointPublisher;

  private final Timer motionProfilingTimer = new Timer();
  private final TrapezoidProfile motionProfile;

  private Elevator(ElevatorBuilder elevatorBuilder) {
    this.name = elevatorBuilder.name;
    this.elevatorConstants = elevatorBuilder.elevatorConstants;
    this.motors = elevatorBuilder.motors;

    for (TalonFX motor : motors) {
      motor.setPosition(Rotations.zero());
    }

    // Logging Set Up
    this.elevatorNetworkTable = elevatorBuilder.subsystemsNetworkTable.getSubTable(name);

    motorRotationPublishers = new DoublePublisher[motors.length];
    motorVoltagePublishers = new DoublePublisher[motors.length];
    motorVelocityPublishers = new DoublePublisher[motors.length];
    motorSupplyCurrentPublishers = new DoublePublisher[motors.length];

    elevatorHeightPublisher = elevatorNetworkTable.getDoubleTopic("Elevator Height (in)").publish();

    motionProfilingRotationSetpointPublisher =
        elevatorNetworkTable
            .getDoubleTopic("Motion Profiling Motor Rotations Setpoint (rots)")
            .publish();
    motionProfilingVelocitySetpointPublisher =
        elevatorNetworkTable
            .getDoubleTopic("Motion Profiling Motor Velocity Setpoint (rps)")
            .publish();

    motionProfile =
        new TrapezoidProfile(
            new TrapezoidProfile.Constraints(
                elevatorConstants.maxElevatorVelocityMP.in(Units.RotationsPerSecond),
                elevatorConstants.maxElevatorAccelerationMP.in(Units.RotationsPerSecondPerSecond)));

    for (int i = 0; i < motors.length; i++) {
      motorRotationPublishers[i] =
          elevatorNetworkTable.getDoubleTopic("Motor " + i + " Rotation (rots)").publish();
      motorVoltagePublishers[i] =
          elevatorNetworkTable.getDoubleTopic("Motor " + i + " Voltage (volts)").publish();
      motorVelocityPublishers[i] =
          elevatorNetworkTable.getDoubleTopic("Motor " + i + " Velocity (rps)").publish();
      motorSupplyCurrentPublishers[i] =
          elevatorNetworkTable.getDoubleTopic("Motor " + i + " Current (amps)").publish();
    }

    currentMotorsSetpointPublisher =
        elevatorNetworkTable.getDoubleTopic("Current Motor Setpoint (rots)").publish();

    if (Robot.isSimulation()) {
      // Simulation Set Up
      elevatorSim =
          new ElevatorSim(
              elevatorConstants.getElevatorMotorGearbox(),
              elevatorConstants.getMotorToElevatorGearing().getGearRatio(),
              elevatorConstants.getCarriageWeight().in(Kilograms),
              elevatorConstants.getPulleyRadius().in(Meters),
              elevatorConstants.getMinElevatorHeight().in(Meters),
              elevatorConstants.getMaxElevatorHeight().in(Meters),
              elevatorConstants.getGravityApplicable(),
              elevatorConstants.getMinElevatorHeight().in(Meters));

      // Mechanism 2D (Simulation Visualization Set Up).
      elevatorMechanism =
          new Mechanism2d(
              elevatorConstants.getMaxElevatorHeight().in(Meters) * 2,
              elevatorConstants.getMaxElevatorHeight().in(Meters) * 2);

      elevatorMechanismRoot =
          elevatorMechanism.getRoot(
              name + " Root",
              elevatorConstants.getMaxElevatorHeight().in(Meters)
                  * (elevatorConstants.getGravityApplicable() ? 1 : 0.5),
              elevatorConstants.getMaxElevatorHeight().in(Meters)
                  * (elevatorConstants.getGravityApplicable() ? 0.5 : 1));

      elevatorMechanismLigament =
          elevatorMechanismRoot.append(
              new MechanismLigament2d(
                  name + " Ligament",
                  elevatorConstants.getMinElevatorHeight().in(Meters),
                  elevatorConstants.getGravityApplicable() ? 90 : 0));

      SmartDashboard.putData(name, elevatorMechanism);

      int i = 0;
      simMotors = new TalonFXSimState[motors.length];
      for (TalonFX motor : motors) {
        simMotors[i] = motor.getSimState();
        simMotors[i].Orientation = ChassisReference.Clockwise_Positive;

        // TODO: Maybe update this with a battery sim later down the line.
        // NOTE: This may need to be moved to simulation periodic if it doesn't currently.
        simMotors[i].setSupplyVoltage(13);
        i++; // I forgot to increment i, so it would just assign all motorsims to index 0, and a
        // null error would be thrown in sim.
      }
    }
  }

  /**
   * Sets the setpoint that the motor will move toward.
   *
   * @param motorsSetpoint Position for the motor to move to with a motion profile.
   * @return A command to be bound to a trigger
   */
  public Command moveToRotationMotionProfiled(Angle motorsSetpoint) {

    TrapezoidProfile.State startingState = new TrapezoidProfile.State();
    TrapezoidProfile.State endingState =
        new TrapezoidProfile.State(motorsSetpoint.in(Rotations), 0);

    // TODO: Maybe run motion profiling for each motor individually? Will need to test in sim and
    // the real robot.
    return startRun(
            () -> {
              motionProfilingTimer.restart();
              currentMotorsSetpoint = motorsSetpoint;

              startingState.position = motors[0].getPosition().getValue().in(Units.Rotations);
              startingState.velocity =
                  motors[0].getVelocity().getValue().in(Units.RotationsPerSecond);
            },
            () -> {

              // Units of calculatedPosRots will be in rotations.
              TrapezoidProfile.State calculatedPosRots =
                  motionProfile.calculate(motionProfilingTimer.get(), startingState, endingState);

              // Logging
              motionProfilingRotationSetpoint = Rotations.of(calculatedPosRots.position);
              motionProfilingVelocitySetpoint = RotationsPerSecond.of(calculatedPosRots.velocity);

              // Default unit for .withPosition() and .withVelocity() is rotations.
              for (TalonFX motor : motors) {
                motor.setControl(
                    motorPositionalControl
                        .withPosition(calculatedPosRots.position)
                        .withVelocity(calculatedPosRots.velocity));
              }
            })
        .until(() -> motionProfile.isFinished(motionProfilingTimer.get()))
        .andThen(
            () -> {
              for (var motor : motors) {
                motor.disable();
              }
            });
  }

  public void controlMotorsWithVoltage(Voltage targetVoltage) {
    for (TalonFX motor : motors) {
      motor.setVoltage(targetVoltage.in(Volts));
    }
  }

  @Override
  public void periodic() {
    // Only log the motor rotations because other motor values (i.e. voltage and velocity) are
    // logged to the hoot logs.
    int i = 0;
    for (TalonFX motor : motors) {
      // Log the position of each motor.
      motorRotationPublishers[i].accept(motor.getPosition().getValueAsDouble());
      motorVoltagePublishers[i].accept(motor.getMotorVoltage().getValueAsDouble());
      motorVelocityPublishers[i].accept(motor.getVelocity().getValueAsDouble());
      motorSupplyCurrentPublishers[i].accept(motor.getSupplyCurrent().getValueAsDouble());
      i++;
    }

    currentMotorsSetpointPublisher.accept(motors[0].getPosition().getValueAsDouble());
    motionProfilingRotationSetpointPublisher.accept(motionProfilingRotationSetpoint.in(Rotations));
    motionProfilingVelocitySetpointPublisher.accept(
        motionProfilingVelocitySetpoint.in(RotationsPerSecond));
  }

  @Override
  public void simulationPeriodic() {
    double sumOfVoltage = 0.0;
    for (TalonFX motor : motors) {
      sumOfVoltage += motor.getMotorVoltage().getValueAsDouble();
    }
    double averageMotorVoltage = sumOfVoltage / motors.length;

    elevatorSim.setInputVoltage(averageMotorVoltage);
    elevatorSim.update(0.02);

    for (TalonFXSimState simMotor : simMotors) {
      // TODO: Maybe update this with a battery sim later down the line.
      // NOTE: This may need to be moved to simulation periodic if it doesn't currently.
      simMotor.setSupplyVoltage(13);
    }

    for (TalonFXSimState motorSim : simMotors) {
      motorSim.setRawRotorPosition(
          convertElevatorLinearMeasureToMotorAngular(elevatorSim.getPositionMeters()));
      motorSim.setRotorVelocity(
          convertElevatorLinearMeasureToMotorAngular(elevatorSim.getVelocityMetersPerSecond()));
    }

    elevatorHeightPublisher.accept(elevatorSim.getPositionMeters());
    elevatorMechanismLigament.setLength(elevatorSim.getPositionMeters());
  }

  /**
   * Converts linear measures from the elevator (i.e. position, velocity) to motor angular values.
   *
   * @param elevatorLinearValueMeters Value of the elevators positon (meters)/velocity (meters/sec)
   * @return The value converted for the motor in the gearbox (rots or rots/sec).
   */
  private double convertElevatorLinearMeasureToMotorAngular(double elevatorLinearValueMeters) {
    return (elevatorLinearValueMeters
            / (2 * Math.PI * elevatorConstants.pulleyRadius.in(Meters))) // Pulley rotations
        * elevatorConstants.motorToElevatorGearing.getGearRatio();
  }

  /**
   * Converts position from the elevator to motor rotation.
   *
   * @param elevatorLinearValue Value of the elevators positon (meters)/velocity (meters/sec)
   * @return The value converted for the motor in the gearbox (rots or rots/sec).
   */
  public Angle convertElevatorDistanceToMotorPosition(Distance elevatorLinearValue) {
    return Rotations.of(convertElevatorLinearMeasureToMotorAngular(elevatorLinearValue.in(Meters)));
  }

  /** Builder class to construct {@link Elevator} instances. */
  public static class ElevatorBuilder {
    // All variables here are required to be non-null (filled out).
    private String name;
    private ElevatorConstants elevatorConstants;
    private TalonFX[] motors;
    private NetworkTable subsystemsNetworkTable;

    public ElevatorBuilder withName(String name) {
      this.name = name;
      return this;
    }

    public ElevatorBuilder withElevatorConstants(ElevatorConstants elevatorConstants) {
      this.elevatorConstants = elevatorConstants;
      return this;
    }

    public ElevatorBuilder withMotors(TalonFX... motors) {
      this.motors = motors;
      return this;
    }

    public ElevatorBuilder withNetworkTable(NetworkTable subsystemsNetworkTable) {
      this.subsystemsNetworkTable = subsystemsNetworkTable;
      return this;
    }

    public Elevator build() {
      Objects.requireNonNull(name, "Elevator name cannot be null.");
      if (name.trim().isEmpty()) {
        throw new IllegalArgumentException("Elevator name cannot be empty.");
      }

      Objects.requireNonNull(elevatorConstants, "ElevatorConstants cannot be null.");
      Objects.requireNonNull(motors, "LeaderMotors cannot be null.");
      Objects.requireNonNull(subsystemsNetworkTable, "ElevatorNetworkTable cannot be null.");

      return new Elevator(this);
    }
  }
}
