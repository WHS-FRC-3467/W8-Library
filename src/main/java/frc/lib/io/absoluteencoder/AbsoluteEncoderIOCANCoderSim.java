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

import static org.wpilib.units.Units.Rotations;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.sim.CANcoderSimState;
import frc.lib.util.Device;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;

/**
 * Simulated hardware implementation of AbsoluteEncoderIO using CTRE CANcoder.
 *
 * <p>Interfaces with a CTRE CANcoder absolute magnetic encoder over the CAN bus. Provides
 * high-resolution absolute position sensing for mechanisms like swerve modules, arms, and turrets.
 * Uses Phoenix 6 API with signal-based updates.
 */
public class AbsoluteEncoderIOCANCoderSim extends AbsoluteEncoderIOCANCoder implements AbsoluteEncoderIOSim {

    private final CANcoderSimState simState;

    /** Upper bound of the absolute position range {@code [d - 1, d)}, in encoder rotations. */
    private final double discontinuityPoint;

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
    public AbsoluteEncoderIOCANCoderSim(
            Device.CAN id,
            CANcoderConfiguration configuration,
            double encoderToMechanismRatio,
            double updateFrequencyHz) {
        super(id, configuration, encoderToMechanismRatio, updateFrequencyHz);
        simState = CANCoder.getSimState();
        discontinuityPoint = configuration.MagnetSensor.AbsoluteSensorDiscontinuityPoint;
    }

    @Override
    public void updateInputs(AbsoluteEncoderInputs inputs) {
        simState.setSupplyVoltage(RobotController.getBatteryVoltage());
        super.updateInputs(inputs);

        /*
         * Real hardware keeps the absolute position within [d - 1, d) encoder rotations, where d is the configured
         * AbsoluteSensorDiscontinuityPoint, but the raw position fed to the sim is continuous (as CANcoderSimState
         * requires), so the simulated reading can fall outside that range. Wrap it in encoder space, as the hardware
         * does, before converting back to mechanism space.
         */
        double ratio = getEncoderToMechanismRatio();
        double encoderRotations = inputs.angle.in(Rotations) * ratio;
        double wrappedRotations = encoderRotations - Math.floor(encoderRotations - discontinuityPoint + 1.0);
        inputs.angle = Rotations.of(wrappedRotations / ratio);
    }

    /**
     * Setter for the mechanism angle from which the encoder reading is simulated.
     *
     * @param angle The mechanism-space angle to simulate an encoder reading for
     */
    @Override
    public void setMechanismAngle(Angle angle) {
        simState.setRawPosition(angle.times(getEncoderToMechanismRatio()));
    }
}
