package com.team2813.subsystems.led;

import static com.team2813.Constants.CANDLE_ID;

import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.RGBWColor;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LED extends SubsystemBase {

  public LED() {}

  private final int LED_START_INDEX = 0; // This should be correct, will need to test however
  private final int LED_END_INDEX =
      7; // This will need to be much higher, but how high is unknown untill we can test the LED
  // strip
  private final CANdle candle = new CANdle(CANDLE_ID);
  private final SolidColor candleSolidColorControl = new SolidColor(LED_START_INDEX, LED_END_INDEX);
  private final RainbowAnimation candleRainbowColor =
      new RainbowAnimation(LED_START_INDEX, LED_END_INDEX);
  private final SolidColor setLEDOne = new SolidColor(0, 0);

  public void setColorAll(int red, int green, int blue) {
    // set them color of the leds to all have the specfied color mix of red, green and blue
    candle.setControl(candleSolidColorControl.withColor(new RGBWColor(red, green, blue)));
  }

  public Command setColorAllCommand(int red, int green, int blue) {
    return Commands.runOnce(() -> setColorAll(red, green, blue), this);
  }

  public void setColorRainbow() {
    // set the color of the leds to be rainbow
    candle.setControl(candleRainbowColor);
  }

  public Command setColorRainbowCommand() {
    return Commands.runOnce(() -> setColorRainbow(), this);
  }

  public void turnOff() {
    // turn all the LEDs off. This could be accomplished through a set color 0, 0, 0, but this is
    // easier to see
    setColorAll(0, 0, 0);
  }

  public Command turnOffCommand() {
    return Commands.runOnce(() -> turnOff());
  }

  public void setLED_0_ToAColor(int red, int green, int blue) {
    candle.setControl(setLEDOne.withColor(new RGBWColor(red, green, blue)));
  }

  public Command setLED_0_ToAColorCommand(int red, int green, int blue) {
    return Commands.runOnce(() -> setLED_0_ToAColor(red, green, blue));
  }
}
