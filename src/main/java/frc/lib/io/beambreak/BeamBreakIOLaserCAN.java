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
package frc.lib.io.beambreak;

import static org.wpilib.units.Units.Millimeters;

import au.grapplerobotics.LaserCan;
import au.grapplerobotics.interfaces.LaserCanInterface;
import au.grapplerobotics.interfaces.LaserCanInterface.Measurement;
import au.grapplerobotics.interfaces.LaserCanInterface.RangingMode;
import au.grapplerobotics.interfaces.LaserCanInterface.RegionOfInterest;
import au.grapplerobotics.interfaces.LaserCanInterface.TimingBudget;
import frc.lib.util.CANUpdateThread;
import frc.lib.util.Device;
import java.util.logging.Level;
import java.util.logging.Logger;
import lombok.Getter;
import org.wpilib.units.measure.Distance;
import org.wpilib.util.Alert;

/** A beam break sensor implementation that uses a LaserCAN */
public class BeamBreakIOLaserCAN implements BeamBreakIO {
    private static final Logger LOGGER = Logger.getLogger(BeamBreakIOLaserCAN.class.getName());
    private final LaserCan laserCAN;

    @Getter
    private final String name;

    private final Distance triggerDistance;
    private final Alert disconnectedAlert;

    /**
     * Updates the laser CAN config with the update thread, logging failure to dashboard
     * @param rangingMode
     * @param regionOfInterest
     * @param timingBudget
     */
    public void config(RangingMode rangingMode, RegionOfInterest regionOfInterest, TimingBudget timingBudget) {
        var updateThread = new CANUpdateThread();
        updateThread
                .grappleCheckErrorAndRetry(() -> laserCAN.setRangingMode(rangingMode))
                .exceptionally(e -> {
                    LOGGER.log(Level.SEVERE, e.getMessage());
                    return null;
                });
        updateThread
                .grappleCheckErrorAndRetry(() -> laserCAN.setTimingBudget(timingBudget))
                .exceptionally(e -> {
                    LOGGER.log(Level.SEVERE, e.getMessage());
                    return null;
                });
        updateThread
                .grappleCheckErrorAndRetry(() -> laserCAN.setRegionOfInterest(regionOfInterest))
                .exceptionally(e -> {
                    LOGGER.log(Level.SEVERE, e.getMessage());
                    return null;
                });
        updateThread.close();
    }

    /**
     * Constructs a new {@link BeamBreakIOLaserCAN} with specified parameters and configuration.
     *
     * @param can The CAN device to which the sensor is connected.
     * @param name A human-readable name for the sensor instance.
     * @param triggerDistance The distance at which the BeamBreak is triggered.
     * @param rangingMode The ranging mode to configure on the sensor.
     * @param regionOfInterest The region of interest setting for the sensor.
     * @param timingBudget The timing budget setting that controls measurement speed/accuracy.
     */
    public BeamBreakIOLaserCAN(
            Device.CAN can,
            String name,
            Distance triggerDistance,
            RangingMode rangingMode,
            RegionOfInterest regionOfInterest,
            TimingBudget timingBudget) {
        this.name = name;
        this.triggerDistance = triggerDistance;
        disconnectedAlert =
                new Alert("LaserCAN_" + name + "_disconnect", "LaserCAN: " + name + ", Disconnected", Alert.Level.HIGH);

        laserCAN = new LaserCan(
                can.canPort()
                        .orElseThrow(() -> new IllegalArgumentException(
                                "LaserCAN " + name + " must be on a native SystemCore CAN bus," + " got " + can.bus())),
                can.id());

        config(rangingMode, regionOfInterest, timingBudget);
    }

    @Override
    public void updateInputs(BeamBreakInputs inputs) {
        Measurement measure = laserCAN.getMeasurement();

        if (measure == null) {
            disconnectedAlert.set(true);
            inputs.isBroken = false;
            return;
        }

        disconnectedAlert.set(false);
        if (measure.status != LaserCanInterface.LASERCAN_STATUS_VALID_MEASUREMENT) {
            inputs.isBroken = false;
            return;
        }
        inputs.isConnected = true;
        inputs.isBroken = Millimeters.of(measure.distance_mm).lte(triggerDistance);
    }
}
