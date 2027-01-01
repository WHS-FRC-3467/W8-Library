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

package frc.lib.io.distancesensor;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.hardware.CANrange;
import frc.lib.util.CANUpdateThread;
import frc.lib.util.ConfigSender;
import frc.lib.util.Device;
import org.wpilib.units.measure.Distance;

/** A distance sensor implementation that uses a CANRange */
public class DistanceSensorIOCANRange implements DistanceSensorIO {
    private final CANrange CANRange;

    private final CANUpdateThread updateThread = new CANUpdateThread();
    private final ConfigSender configSender;

    private final StatusSignal<Distance> distance;
    private final StatusSignal<Double> ambientSignal;

    /**
     * Constructs a {@link DistanceSensorIOCANRange} object with the specified CAN ID, name, and
     * configuration.
     *
     * @param id The CANDevice identifying the bus and device ID for this sensor.
     * @param config The CANrangeConfiguration to apply to the sensor upon initialization.
     */
    public DistanceSensorIOCANRange(Device.CAN id, CANrangeConfiguration config) {
        CANRange = new CANrange(id.id(), new CANBus(id.bus()));

        CANrangeConfiguration ownConfig = config.clone(); // It can be sent much later
        configSender = new ConfigSender(
                "CANrange " + id.id() + " on " + id.bus(),
                "Its distance may be wrong.",
                updateThread,
                () -> sendConfig(ownConfig));
        configSender.send();

        ambientSignal = CANRange.getAmbientSignal();
        distance = CANRange.getDistance();
    }

    /** Sends the config once. Tests replace this to make it fail. */
    StatusCode sendConfig(CANrangeConfiguration config) {
        return CANRange.getConfigurator().apply(config);
    }

    @Override
    public void updateInputs(DistanceSensorInputs inputs) {
        configSender.updateAlert();
        inputs.connected = BaseStatusSignal.refreshAll(ambientSignal, distance).isOK();

        if (!inputs.connected) {
            inputs.ambientSignal = 0.0;
            inputs.distance = null;
            return;
        }

        inputs.ambientSignal = ambientSignal.getValue();
        inputs.distance = distance.getValue();
    }
}
