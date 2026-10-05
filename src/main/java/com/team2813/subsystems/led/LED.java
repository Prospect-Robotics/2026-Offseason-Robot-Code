package com.team2813.subsystems.led;

import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.RGBWColor;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LED extends SubsystemBase{
    private final int CANDLE_ID = 3; //change when we have the correct CANdle ID
    private final int LED_START_INDEX = 8; // This should be correct, will need to test however
    private final int LED_END_INDEX = 17; //This will need to be much higher, but how high is unknown untill we can test the LED strip
    private final CANdle candle = new CANdle(CANDLE_ID);
    private final SolidColor candleSolidColorControl = new SolidColor(LED_START_INDEX, LED_END_INDEX);
    private final RainbowAnimation candleRainbowColor = new RainbowAnimation(LED_START_INDEX, LED_END_INDEX);

    public void setColorAll(int red, int green, int blue){
        //set them color of the leds to all have the specfied color mix of red, green and blue
        candle.setControl(candleSolidColorControl.withColor(new RGBWColor(red, green, blue)));
    }

    public void setColorRainbow(){
        //set the color of the leds to be rainbow
        candle.setControl(candleRainbowColor);
    }
}
