package com.team2813.util.subsystem.newelevator;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.Objects;
import java.util.function.Supplier;

public class Elevator<T extends Supplier<Angle>> extends SubsystemBase {
  private ElevatorConstants elevatorConstants;
  private TalonFX[] leaderMotors;
  private TalonFX[] followerMotors;

  private Elevator(ElevatorBuilder<T> elevatorBuilder) {
    this.elevatorConstants = elevatorBuilder.elevatorConstants;
    this.leaderMotors = elevatorBuilder.leaderMotors;
    this.followerMotors = elevatorBuilder.followerMotors;
  }

  public static class ElevatorBuilder<T extends Supplier<Angle>> {
    private ElevatorConstants elevatorConstants;
    private boolean elevatorConstantsSupplied = false;

    private TalonFX[] leaderMotors;
    private boolean leaderMotorsSupplied = false;

    private TalonFX[] followerMotors;
    private boolean followerMotorsSupplied = false;

    public ElevatorBuilder<T> withElevatorConstants(ElevatorConstants elevatorConstants) {
      this.elevatorConstants = elevatorConstants;
      elevatorConstantsSupplied = true;
      return this;
    }

    public ElevatorBuilder<T> withLeaderMotors(TalonFX... leaderMotors) {
      this.leaderMotors = leaderMotors;
      leaderMotorsSupplied = true;
      return this;
    }

    public ElevatorBuilder<T> withFollowerMotors(TalonFX... followerMotors) {
      this.followerMotors = followerMotors;
      followerMotorsSupplied = true;
      return this;
    }

    public Elevator<T> build() {
      Objects.requireNonNull(elevatorConstants, "ElevatorConstants cannot be null.");
      Objects.requireNonNull(leaderMotors, "LeaderMotors cannot be null.");
      Objects.requireNonNull(followerMotors, "FollowerMotors cannot be null.");

      return new Elevator<T>(this);
    }
  }

}
