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

package frc.robot.subsystems.battery;

import lombok.Getter;

/** Tracks how hard the battery has been worked since the robot turned on. */
@Getter
public class BatteryUsage {
    /**
     * Voltage just before the robot was first enabled. With the motors idle this shows how charged
     * the battery is. It stops changing at the first enable.
     */
    private double restingVolts = Double.NaN;

    /** Lowest voltage while enabled, or NaN if not enabled yet. Weak batteries dip lower. */
    private double minVolts = Double.NaN;

    /** Total time spent enabled. */
    private double enabledSeconds = 0.0;

    private boolean wasEnabled = false;
    private double lastTimestampSeconds = Double.NaN;

    /**
     * Updates the numbers. Call once per loop.
     *
     * @param enabled whether the robot is enabled
     * @param volts the battery voltage now
     * @param timestampSeconds the time now
     * @return true if the robot was disabled since the last call
     */
    public boolean update(boolean enabled, double volts, double timestampSeconds) {
        if (wasEnabled) {
            enabledSeconds += timestampSeconds - lastTimestampSeconds;
        }
        if (enabled) {
            minVolts = Double.isNaN(minVolts) ? volts : Math.min(minVolts, volts);
        } else if (!hasBeenEnabled()) {
            restingVolts = volts;
        }

        boolean justDisabled = wasEnabled && !enabled;
        wasEnabled = enabled;
        lastTimestampSeconds = timestampSeconds;
        return justDisabled;
    }

    /**
     * Whether the robot has been enabled since it turned on.
     *
     * @return true from the first enable onward
     */
    public boolean hasBeenEnabled() {
        return !Double.isNaN(minVolts);
    }
}
