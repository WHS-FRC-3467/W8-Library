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
package frc.lib.util;

import au.grapplerobotics.LaserCan;
import au.grapplerobotics.interfaces.LaserCanInterface.RangingMode;
import au.grapplerobotics.interfaces.LaserCanInterface.RegionOfInterest;
import au.grapplerobotics.interfaces.LaserCanInterface.TimingBudget;
import java.util.logging.Level;
import java.util.logging.Logger;

public class LaserCANUtil {
    public static void config(
            Logger logger,
            LaserCan laserCAN,
            RangingMode rangingMode,
            RegionOfInterest regionOfInterest,
            TimingBudget timingBudget) {
        var updateThread = new CANUpdateThread();
        updateThread
                .grappleCheckErrorAndRetry(() -> laserCAN.setRangingMode(rangingMode))
                .exceptionally(e -> {
                    logger.log(Level.SEVERE, e.getMessage());
                    return null;
                });
        updateThread
                .grappleCheckErrorAndRetry(() -> laserCAN.setTimingBudget(timingBudget))
                .exceptionally(e -> {
                    logger.log(Level.SEVERE, e.getMessage());
                    return null;
                });
        updateThread
                .grappleCheckErrorAndRetry(() -> laserCAN.setRegionOfInterest(regionOfInterest))
                .exceptionally(e -> {
                    logger.log(Level.SEVERE, e.getMessage());
                    return null;
                });
        updateThread.close();
    }
}
