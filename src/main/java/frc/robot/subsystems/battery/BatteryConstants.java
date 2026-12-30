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

import static org.wpilib.units.Units.Seconds;

import frc.lib.io.serial.SerialIO;
import frc.lib.io.serial.SerialIOPepperC1Sim;
import frc.lib.io.serial.SerialIOUSB;
import frc.lib.util.PowerProfiler;
import frc.robot.Constants;
import frc.robot.Ports;
import java.nio.file.Path;
import java.util.function.DoubleSupplier;
import lombok.AccessLevel;
import lombok.NoArgsConstructor;
import org.wpilib.system.Filesystem;
import org.wpilib.units.measure.Time;

/**
 * Configuration and factory for the {@link Battery} subsystem.
 *
 * <p>To add a battery: stick an NTAG213, 215 or 216 tag on it and use a phone NFC app to write one
 * plain text record with its name, such as "Battery 7". No code change is needed.
 */
@NoArgsConstructor(access = AccessLevel.PRIVATE)
public class BatteryConstants {
    public static final String NAME = "Battery";

    /** The Pepper C1 reader's default baud rate (C1 software manual, section 5.1). */
    private static final int READER_BAUD_RATE = 115200;

    /** How long after boot to wait for a tag before warning the drive team. */
    public static final Time READ_TIMEOUT = Seconds.of(10.0);

    /** Enabled time that counts as having used a battery. A quick test in the pit is shorter. */
    public static final Time USED_THRESHOLD = Seconds.of(60.0);

    private static final String HISTORY_FILE = "battery-history.csv";

    /**
     * Creates the Battery subsystem with IO implementations for the current robot mode.
     *
     * @return the configured Battery subsystem
     */
    public static Battery get() {
        DoubleSupplier energyWattHours = PowerProfiler.getInstance()::getTotalEnergyWattHours;
        Path directory = Filesystem.getOperatingDirectory().toPath();
        return switch (Constants.CURRENT_MODE) {
            case REAL ->
                new Battery(
                        new SerialIOUSB(NAME, Ports.batteryReader, READER_BAUD_RATE, Constants.LOOP_PERIOD),
                        new BatteryHistoryIOFile(directory.resolve(HISTORY_FILE)),
                        energyWattHours);
            case SIM ->
                new Battery(
                        new SerialIOPepperC1Sim(NAME),
                        new BatteryHistoryIOFile(directory.resolve("logs").resolve(HISTORY_FILE)),
                        energyWattHours);
            case REPLAY -> new Battery(new SerialIO() {}, new BatteryHistoryIO() {}, energyWattHours);
        };
    }
}
