/*
 * Copyright (C) 2026 Windham Windup
 *
 * This program is free software: you can redistribute it and/or modify it under the terms of the
 * GNU General Public License as published by the Free Software Foundation, either version 3 of the
 * License, or any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without
 * even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program. If
 * not, see <https://www.gnu.org/licenses/>.
 */

package frc.lib.io.absoluteencoder;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import frc.lib.util.CANUpdateThread;
import frc.lib.util.Device;
import java.util.logging.Level;
import java.util.logging.Logger;
import org.wpilib.units.measure.Angle;

/**
 * Real hardware implementation of AbsoluteEncoderIO using CTRE CANcoder.
 *
 * <p>Interfaces with a CTRE CANcoder absolute magnetic encoder over the CAN bus. Provides
 * high-resolution absolute position sensing for mechanisms like swerve modules, arms, and turrets.
 * Uses Phoenix 6 API with signal-based updates.
 */
public class AbsoluteEncoderIOCANCoder implements AbsoluteEncoderIO {
    private static final Logger LOGGER = Logger.getLogger(AbsoluteEncoderIOCANCoder.class.getName());

    /** Matches the 50 Hz robot loop: the inputs are read once per loop, so faster is wasted. */
    private static final double DEFAULT_UPDATE_FREQUENCY_HZ = 50.0;

    protected final CANcoder CANCoder;

    /** Measured angle in encoder-space. 0 <= r < 1 with r in rotations. */
    private final StatusSignal<Angle> angle;

    private final CANUpdateThread updateThread = new CANUpdateThread();

    private final double encoderToMechanismRatio;

    /**
     * Constructs a CANcoder interface with the specified configuration.
     *
     * @param id CAN device identifier (ID and bus name)
     * @param configuration CANcoder configuration including magnet offset and sensor direction
     * @param encoderToMechanismRatio Ratio of sensor rotations to mechanism rotations. 1.0 means
     *     the encoder is mounted directly onto the output shaft of the mechanism.
     */
    public AbsoluteEncoderIOCANCoder(
            Device.CAN id, CANcoderConfiguration configuration, double encoderToMechanismRatio) {
        this(id, configuration, encoderToMechanismRatio, DEFAULT_UPDATE_FREQUENCY_HZ);
    }

    /**
     * Constructs a CANcoder interface with the specified configuration and signal update rate. Use a
     * low rate when the encoder is only monitored (e.g. a fused swerve steer CANcoder, whose
     * position the motor reads itself).
     *
     * @param id CAN device identifier (ID and bus name)
     * @param configuration CANcoder configuration including magnet offset and sensor direction
     * @param encoderToMechanismRatio Ratio of sensor rotations to mechanism rotations. 1.0 means
     *     the encoder is mounted directly onto the output shaft of the mechanism.
     * @param updateFrequencyHz Update frequency of the absolute position signal, in Hz
     */
    public AbsoluteEncoderIOCANCoder(
            Device.CAN id,
            CANcoderConfiguration configuration,
            double encoderToMechanismRatio,
            double updateFrequencyHz) {
        CANCoder = new CANcoder(id.id(), new CANBus(id.bus()));

        updateThread
                .ctreCheckErrorAndRetry(() -> CANCoder.getConfigurator().apply(configuration))
                .exceptionally(ex -> {
                    LOGGER.log(Level.SEVERE, ex.toString(), ex);
                    return null;
                });

        this.encoderToMechanismRatio = encoderToMechanismRatio;

        angle = CANCoder.getAbsolutePosition();

        updateThread
                .ctreCheckErrorAndRetry(() -> angle.setUpdateFrequency(updateFrequencyHz))
                .exceptionally(ex -> {
                    LOGGER.log(Level.SEVERE, ex.toString(), ex);
                    return null;
                });
    }

    @Override
    public void updateInputs(AbsoluteEncoderInputs inputs) {
        inputs.connected = BaseStatusSignal.refreshAll(angle).isOK();

        inputs.angle = angle.getValue().div(encoderToMechanismRatio);
    }

    /**
     * Returns the ratio of measured encoder rotations to mechanism rotations. 1.0 means the encoder
     * is mounted directly onto the output shaft of the mechanism.
     *
     * @return Returns the ratio of measured encoder rotations to mechanism rotations
     */
    @Override
    public double getEncoderToMechanismRatio() {
        return encoderToMechanismRatio;
    }

    @Override
    public void close() {
        CANCoder.close();
    }
}
