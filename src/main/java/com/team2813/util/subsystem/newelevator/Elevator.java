package com.team2813.util.subsystem.newelevator;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.Objects;
import java.util.function.Supplier;

/**
 * A generic elevator that allows for resuing logic persistent across all types of elevators (vertical and horizontal).
 * @param <T> The type of the angle supplier used to set the elevator's positional setpoint.
 *           This could be an {@link Enum} that implements {@link Supplier}.
 */
public class Elevator<T extends Supplier<Angle>> extends SubsystemBase {
  private ElevatorConstants elevatorConstants;
  private TalonFX[] leaderMotors;
  private TalonFX[] followerMotors;
  private NetworkTable elevatorNetworkTable;

  /**
   * How many instances of the elevator exist. Mainly used for automatic network table naming.
   * There is no guarantee that this is accurate to the amount of elevator objects that exist in memory (i.e. not GC'd)
   */
  public static int elevatorInstances = 0;

  private Elevator(ElevatorBuilder<T> elevatorBuilder) {
    elevatorInstances++;

    this.elevatorConstants = elevatorBuilder.elevatorConstants;
    this.leaderMotors = elevatorBuilder.leaderMotors;
    this.followerMotors = elevatorBuilder.followerMotors;
    this.elevatorNetworkTable = elevatorBuilder.subsystemsNetworkTable.getSubTable("Elevators/Elevator " + elevatorInstances);
  }

  /**
   * Builder class to construct {@link Elevator} instances.
   * @param <T> The type of the angle supplier used to set the elevator's positional setpoint.
   *           This could be an {@link Enum} that implements {@link Supplier}.
   */
  public static class ElevatorBuilder<T extends Supplier<Angle>> {
    // All variables here are required to be non-null (filled out).
    private ElevatorConstants elevatorConstants;
    private TalonFX[] leaderMotors;
    private TalonFX[] followerMotors;
    private NetworkTable subsystemsNetworkTable;

    public ElevatorBuilder<T> withElevatorConstants(ElevatorConstants elevatorConstants) {
      this.elevatorConstants = elevatorConstants;
      return this;
    }

    public ElevatorBuilder<T> withLeaderMotors(TalonFX... leaderMotors) {
      this.leaderMotors = leaderMotors;
      return this;
    }

    public ElevatorBuilder<T> withFollowerMotors(TalonFX... followerMotors) {
      this.followerMotors = followerMotors;
      return this;
    }

    public ElevatorBuilder<T> withNetworkTable(NetworkTable subsystemsNetworkTable) {
      this.subsystemsNetworkTable = subsystemsNetworkTable;
      return this;
    }

    public Elevator<T> build() {
      Objects.requireNonNull(elevatorConstants, "ElevatorConstants cannot be null.");
      Objects.requireNonNull(leaderMotors, "LeaderMotors cannot be null.");
      Objects.requireNonNull(followerMotors, "FollowerMotors cannot be null.");
      Objects.requireNonNull(subsystemsNetworkTable, "ElevatorNetworkTable cannot be null.");

      return new Elevator<T>(this);
    }
  }
}
