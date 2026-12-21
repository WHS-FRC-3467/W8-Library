// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.actuators.rotary;

import frc.lib.actuators.Actuator;
import frc.lib.io.absoluteencoder.AbsoluteEncoderIO;
import frc.lib.io.absoluteencoder.AbsoluteEncoderInputsAutoLogged;
import frc.lib.io.motor.MotorIO;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.BaseUnits;
import org.wpilib.units.measure.Angle;

/**
 * Abstract base class for rotary mechanisms that pivot around an axis. Examples include arms,
 * hoods, and pivots. Supports position control with optional absolute encoder feedback and 3D
 * visualization.
 *
 * @param <ConfigType> the type which holds the MotorIO implementation's config
 */
public abstract class RotaryActuator<ConfigType> extends Actuator<ConfigType> {

    public record EncoderData<E extends AbsoluteEncoderIO>(String name, E io) {}

    protected final AbsoluteEncoderInputsAutoLogged absoluteEncoderInputs = new AbsoluteEncoderInputsAutoLogged();
    protected final Optional<? extends EncoderData<?>> absoluteEncoder;

    public RotaryActuator(String name, MotorIO<ConfigType> io, Optional<? extends EncoderData<?>> absoluteEncoder) {
        super(name, io);
        this.absoluteEncoder = absoluteEncoder;
    }

    // Checks if mechanism is near a goal position within a specified tolerance
    public boolean nearGoal(Angle goalAngle, Angle tolerance) {
        return MathUtil.isNear(
                getPosition().in(BaseUnits.AngleUnit),
                goalAngle.in(BaseUnits.AngleUnit),
                tolerance.in(BaseUnits.AngleUnit));
    }

    @Override
    public void periodic() {
        // First, refresh motor inputs from hardware in the base class.
        super.periodic();

        // Finally, update and log absolute encoder inputs if present.
        absoluteEncoder.ifPresent(encoder -> {
            encoder.io().updateInputs(absoluteEncoderInputs);
            Logger.processInputs(encoder.name(), absoluteEncoderInputs);
        });
    }

    @Override
    public void close() {
        super.close();
        absoluteEncoder.ifPresent(encoder -> encoder.io().close());
    }
}
