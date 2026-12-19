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
package frc.lib.actuators;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import frc.lib.io.absoluteencoder.AbsoluteEncoderIO;
import frc.lib.io.absoluteencoder.AbsoluteEncoderIOCANCoder;
import frc.lib.io.absoluteencoder.AbsoluteEncoderIOCANCoderSim;
import frc.lib.io.absoluteencoder.AbsoluteEncoderIOSim;
import frc.lib.io.motor.MotorIOTalonFX.TalonFXFollower;
import frc.lib.util.Device;
import java.util.Optional;
import lombok.AccessLevel;
import lombok.NoArgsConstructor;

/** A utility class that assists with mechanism generation. */
@NoArgsConstructor(access = AccessLevel.PRIVATE)
public class ActuatorUtil {

    /** A configuration record representing the information necessary to create a TalonFXFollower object. */
    public record FollowerConfig(Device.CAN port, boolean opposesMain) {}
    /** A configuration record representing the information necessary to create an absolute CANcoder object. */
    public record EncoderConfig(
            Device.CAN id, CANcoderConfiguration config, double encoderToMechanismRatio, double updateFrequencyHz) {}

    /**
     * Return an array of TalonFX followers for use in mechanism generation. Providing no follower configuration
     * objects safely returns a zero length array of followers for mechanisms without followers.
     *
     * @param numMotors The number of motors in the motor group, including the leader + all followers
     * @param configs Relevant {@link FollowerConfig} objects, one for each follower
     *
     * @return An array of followers for use in mechanism generation
     */
    public static TalonFXFollower[] getFollowers(int numMotors, FollowerConfig... configs) {
        int configsLength = configs.length;
        int numFollowers = numMotors - 1;
        if (configsLength != numFollowers) {
            throw new IllegalArgumentException(String.format(
                    "Number of followers (%d) doesn't match passed number of follower configs (%d)",
                    numFollowers, configsLength));
        }
        TalonFXFollower[] followers = new TalonFXFollower[numFollowers];
        for (int i = 0; i < numFollowers; i++) {
            followers[i] = new TalonFXFollower(configs[i].port(), configs[i].opposesMain());
        }
        return followers;
    }

    /**
     * Return a real absolute CANcoder. Passing null into the parameter list safely returns an empty encoder
     * object for mechanisms without an external encoder.
     *
     * @param config Relevant {@link EncoderConfig} object
     *
     * @return a real CANcoder object for use in mechanism generation
     */
    public static Optional<AbsoluteEncoderIO> getRealEncoder(EncoderConfig config) {
        if (config == null) {
            return Optional.empty();
        }
        return Optional.of(new AbsoluteEncoderIOCANCoder(
                config.id(), config.config(), config.encoderToMechanismRatio(), config.updateFrequencyHz()));
    }

    /**
     * Return a simulated absolute CANcoder. Passing null into the parameter list safely returns an empty encoder
     * object for mechanisms without an external encoder.
     *
     * @param config Relevant {@link EncoderConfig} object
     *
     * @return a simulated CANcoder object for use in mechanism generation
     */
    public static Optional<AbsoluteEncoderIOSim> getSimulatedEncoder(EncoderConfig config) {
        if (config == null) {
            return Optional.empty();
        }
        return Optional.of(new AbsoluteEncoderIOCANCoderSim(
                config.id(), config.config(), config.encoderToMechanismRatio(), config.updateFrequencyHz()));
    }
}
