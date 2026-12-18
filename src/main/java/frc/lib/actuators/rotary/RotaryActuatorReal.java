// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.actuators.rotary;

import frc.lib.io.absoluteencoder.AbsoluteEncoderIO;
import frc.lib.io.motor.MotorIO;
import java.util.Optional;

/**
 * A real implementation of the generic RotaryActuator base class that interacts with a physical
 * motor through a MotorIO interface.
 */
public class RotaryActuatorReal extends RotaryActuator<MotorIO, AbsoluteEncoderIO> {
    public RotaryActuatorReal(
            String name,
            MotorIO io,
            Optional<RotaryMechCharacteristics> characteristics,
            Optional<AbsoluteEncoderIO> absoluteEncoder,
            String encoderName) {
        super(name, characteristics, io, absoluteEncoder, encoderName);
    }
}
