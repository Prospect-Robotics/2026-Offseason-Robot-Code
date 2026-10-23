package com.team2813.subsystems.kicker;

import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.Voltage;

public class KickerIOReal implements KickerIO {
  private final TalonFX motor;

  public KickerIOReal() {
    motor = new TalonFX(KickerConstants.KICKER_MOTOR_ID, new CANBus("mech"));
    motor.getConfigurator().apply(KickerConstants.KICKER_MOTOR_CONFIG);
  }

  @Override
  public void updateState(KickerIOInputs inputs) {
    inputs.motorVoltage = motor.getMotorVoltage().getValue();
    inputs.motorRotationalVelocity = motor.getVelocity().getValue();
    inputs.motorStatorCurrent = motor.getStatorCurrent().getValue();
    inputs.motorSupplyCurrent = motor.getSupplyCurrent().getValue();
  }

  @Override
  public void setMotorVoltage(Voltage kickerMotorVoltage) {
    motor.setVoltage(kickerMotorVoltage.in(Volts));
  }

  @Override
  public void close() {
    motor.close();
  }
}
