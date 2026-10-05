package com.team2813.util.subsystem.newelevator;

import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.team2813.Robot;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Objects;
import java.util.function.Supplier;

// TODO: Eventually figure out a way to set up motors in the code here.
/**
 * A generic elevator that allows for resuing logic persistent across all types of elevators
 * (vertical and horizontal).
 *
 * @param <T> The type of the angle supplier used to set the elevator's positional setpoint. This
 *     could be an {@link Enum} that implements {@link Supplier}.
 */
public class Elevator<T extends Supplier<Angle>> extends SubsystemBase {

  /**
   * How many instances of the elevator exist. Mainly used for automatic network table naming. There
   * is no guarantee that this is accurate to the amount of elevator objects that exist in memory
   * (i.e. not GC'd)
   */
  public static int elevatorInstances = 0;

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
  private final ElevatorSim elevatorSim;

  private Mechanism2d elevatorMechanism;
  private MechanismRoot2d elevatorMechanismRoot;
  private MechanismLigament2d elevatorMechanismLigament;

  // TODO: Maybe do away with motion profiling because motion magic is better oriented.
  // General stuff for Motion Profiling
  //  private Angle motionProfilingRotationSetpoint;
  //  private AngularVelocity motionProfilingVelocitySetpoint;

  private Elevator(ElevatorBuilder<T> elevatorBuilder) {
    elevatorInstances++;

    this.elevatorConstants = elevatorBuilder.elevatorConstants;
    this.motors = elevatorBuilder.motors;

    // Logging Set Up
    this.elevatorNetworkTable =
        elevatorBuilder.subsystemsNetworkTable.getSubTable(
            "Elevators/Elevator " + elevatorInstances);

    motorRotationPublishers = new DoublePublisher[motors.length];
    motorVoltagePublishers = new DoublePublisher[motors.length];
    motorVelocityPublishers = new DoublePublisher[motors.length];
    motorSupplyCurrentPublishers = new DoublePublisher[motors.length];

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
            "Elevator " + elevatorInstances + " Root",
            elevatorConstants.getMaxElevatorHeight().in(Meters),
            elevatorConstants.getMaxElevatorHeight().in(Meters) * 0.5);

    elevatorMechanismLigament =
        elevatorMechanismRoot.append(
            new MechanismLigament2d(
                "Elevator " + elevatorInstances + " Ligament",
                elevatorConstants.getMinElevatorHeight().in(Meters),
                (elevatorConstants.getGravityApplicable()) ? 0 : 90));

    if (Robot.isSimulation()) {
      int i = 0;
      simMotors = new TalonFXSimState[motors.length];
      for (TalonFX motor : motors) {
        simMotors[i] = motor.getSimState();

        // TODO: Maybe update this with a battery sim later down the line.
        // NOTE: This may need to be moved to simulation periodic if it doesn't currently.
        simMotors[i].setSupplyVoltage(13);
      }
    }
  }

  @Override
  public void periodic() {
    // Only log the motor rotations because other motor values (i.e. voltage and velocity) are
    // logged to the hoot logs.
    int i = 0;
    for (TalonFX motor : motors) {
      // Log the position of each motor.
      motorRotationPublishers[i++].accept(motor.getPosition().getValueAsDouble());
    }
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

    for (TalonFXSimState motorSim : simMotors) {
      motorSim.setRawRotorPosition(
          convertElevatorLinearMeasureToMotorRotation(elevatorSim.getPositionMeters()));
      motorSim.setRotorVelocity(
          convertElevatorLinearMeasureToMotorRotation(elevatorSim.getVelocityMetersPerSecond()));
    }

    elevatorMechanismLigament.setLength(elevatorSim.getPositionMeters());
  }

  /**
   * Converts linear measures from the elevator (i.e. position, velocity) to motor angular values
   *
   * @param elevatorLinearValueMeters Value of the elevators positon (meters)/velocity (meters/sec)
   * @return The value converted for the motor in the gearbox.
   */
  private double convertElevatorLinearMeasureToMotorRotation(double elevatorLinearValueMeters) {
    return (elevatorLinearValueMeters / (2 * Math.PI * elevatorConstants.pulleyRadius.in(Meters)))
        * elevatorConstants.motorToElevatorGearing.getGearRatio();
  }

  /**
   * Builder class to construct {@link Elevator} instances.
   *
   * @param <T> The type of the angle supplier used to set the elevator's positional setpoint. This
   *     could be an {@link Enum} that implements {@link Supplier}.
   */
  public static class ElevatorBuilder<T extends Supplier<Angle>> {
    // All variables here are required to be non-null (filled out).
    private ElevatorConstants elevatorConstants;
    private TalonFX[] motors;
    private NetworkTable subsystemsNetworkTable;

    public ElevatorBuilder<T> withElevatorConstants(ElevatorConstants elevatorConstants) {
      this.elevatorConstants = elevatorConstants;
      return this;
    }

    public ElevatorBuilder<T> withMotors(TalonFX... motors) {
      this.motors = motors;
      return this;
    }

    public ElevatorBuilder<T> withNetworkTable(NetworkTable subsystemsNetworkTable) {
      this.subsystemsNetworkTable = subsystemsNetworkTable;
      return this;
    }

    public Elevator<T> build() {
      Objects.requireNonNull(elevatorConstants, "ElevatorConstants cannot be null.");
      Objects.requireNonNull(motors, "LeaderMotors cannot be null.");
      Objects.requireNonNull(subsystemsNetworkTable, "ElevatorNetworkTable cannot be null.");

      return new Elevator<T>(this);
    }
  }
}
