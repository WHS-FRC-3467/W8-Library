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
 * hoods, and pivots. Supports position control with optional absolute encoder feedback.
 *
 * @param <ConfigType> the type which holds the MotorIO implementation's config
 */
public abstract class RotaryActuator<ConfigType> extends Actuator<ConfigType> {

    /**
     * The physical hard stops of a {@link RotaryActuator}, for mechanisms whose travel is limited.
     *
     * <p>When present, the motor's encoder is set to {@code minAngle} at construction, so the
     * mechanism must be resting against its lower hard stop when the robot starts. In a {@link
     * RotaryActuatorSim}, the simulated mechanism also starts at {@code minAngle} and cannot move
     * outside {@code [minAngle, maxAngle]}.
     *
     * @param minAngle The angle of the lower hard stop, where the mechanism rests at startup
     * @param maxAngle The angle of the upper hard stop
     */
    public record HardLimits(Angle minAngle, Angle maxAngle) {
        /** Returns no hard limits, for a mechanism that can rotate freely. */
        public static Optional<HardLimits> none() {
            return Optional.empty();
        }

        /**
         * Returns hard limits with the given bounds.
         *
         * @param minAngle The angle of the lower hard stop, where the mechanism rests at startup
         * @param maxAngle The angle of the upper hard stop
         * @return the hard limits
         */
        public static Optional<HardLimits> of(Angle minAngle, Angle maxAngle) {
            return Optional.of(new HardLimits(minAngle, maxAngle));
        }
    }

    /**
     * An absolute encoder attached to a {@link RotaryActuator}.
     *
     * @param <E> the type of the absolute encoder's IO implementation
     * @param name The name the encoder's inputs are logged under
     * @param io The encoder's IO implementation
     */
    public record EncoderData<E extends AbsoluteEncoderIO>(String name, E io) {}

    protected final AbsoluteEncoderInputsAutoLogged absoluteEncoderInputs = new AbsoluteEncoderInputsAutoLogged();
    protected final Optional<? extends EncoderData<?>> absoluteEncoder;

    /**
     * Constructs a rotary mechanism.
     *
     * @param name Name of the rotary mechanism
     * @param io MotorIO implementation for the mechanism's motors
     * @param hardLimits The mechanism's hard stops, or {@link HardLimits#none()} if it can rotate
     *     freely. When present, the motor's encoder is set to the lower limit.
     * @param absoluteEncoder The mechanism's absolute encoder, if it has one
     */
    public RotaryActuator(
            String name,
            MotorIO<ConfigType> io,
            Optional<HardLimits> hardLimits,
            Optional<? extends EncoderData<?>> absoluteEncoder) {
        super(name, io);
        this.absoluteEncoder = absoluteEncoder;

        hardLimits.ifPresent(l -> io.setEncoderPosition(l.minAngle()));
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
