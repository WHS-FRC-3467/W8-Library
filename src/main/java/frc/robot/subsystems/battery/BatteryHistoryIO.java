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

import org.littletonrobotics.junction.AutoLog;

/**
 * Remembers how batteries were used across reboots.
 *
 * <p>What was remembered is logged as an input because it comes from outside the robot code. That
 * way AdvantageKit replay sees the same history the robot did.
 */
public interface BatteryHistoryIO {

    @AutoLog
    abstract class BatteryHistoryInputs {
        /** UID of the battery that was in the robot last time, or "" if there is no history. */
        public String lastUid = "";

        /** How long the robot was enabled on that battery since it was put in. */
        public double lastEnabledSeconds = 0.0;
    }

    /** Why a line is being added to the history. */
    enum Event {
        /** The battery was identified after the robot turned on. */
        BOOT,
        /** The robot was just disabled, so the usage numbers have changed. */
        DISABLED
    }

    /**
     * One line of history. The usage numbers count from when the robot turned on.
     *
     * @param event why this line was written
     * @param uid the battery tag's UID
     * @param name the battery's name, or "" if its tag has none
     * @param match which match this is, or "" outside of a match
     * @param restingVolts voltage before the robot was first enabled
     * @param minVolts lowest voltage while enabled, or NaN if not enabled yet
     * @param energyWattHours energy used
     * @param enabledSeconds time spent enabled
     */
    record Entry(
            Event event,
            String uid,
            String name,
            String match,
            double restingVolts,
            double minVolts,
            double energyWattHours,
            double enabledSeconds) {}

    /**
     * Updates the inputs with what was remembered from before this boot.
     *
     * @param inputs The structure to populate.
     */
    public default void updateInputs(BatteryHistoryInputs inputs) {}

    /**
     * Adds a line to the history.
     *
     * @param entry The line to add.
     */
    public default void append(Entry entry) {}
}
