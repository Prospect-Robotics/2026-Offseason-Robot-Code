package com.team2813.subsystems.kicker;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class Kicker extends SubsystemBase{
    private TalonFX motor;
    private int canId = 1;

    public Kicker() {
        motor = new TalonFX(canId);
    }

    public void spinInward(){
        // motor
    }
}


