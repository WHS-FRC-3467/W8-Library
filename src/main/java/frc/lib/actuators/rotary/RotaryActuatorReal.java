// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.actuators.rotary;

import frc.lib.io.motor.MotorIO;
import java.util.Optional;

/**
 * A real implementation of the generic RotaryActuator base class that interacts with a physical
 * motor through a MotorIO interface.
 *
 * @param <ConfigType> the type which holds the MotorIO implementation's config
 */
public class RotaryActuatorReal<ConfigType> extends RotaryActuator<ConfigType> {
    /**
     * Constructs a real rotary mechanism.
     *
     * @param name Name of the rotary mechanism
     * @param io MotorIO implementation for the mechanism's motors
     * @param hardLimits The mechanism's hard stops, or {@link HardLimits#none()} if it can rotate
     *     freely. When present, the motor's encoder is set to the lower limit, so the mechanism must
     *     be resting against its lower hard stop when the robot starts.
     * @param absoluteEncoder The mechanism's absolute encoder, if it has one
     */
    public RotaryActuatorReal(
            String name,
            MotorIO<ConfigType> io,
            Optional<HardLimits> hardLimits,
            Optional<? extends EncoderData<?>> absoluteEncoder) {
        super(name, io, hardLimits, absoluteEncoder);
    }
}
