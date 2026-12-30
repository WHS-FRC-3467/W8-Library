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

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.time.Instant;
import java.time.temporal.ChronoUnit;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.RobotController;

/**
 * Keeps battery history in a CSV file, which opens in any spreadsheet.
 *
 * <p>Lines are only ever added to the end, so losing power halfway through a write can damage at
 * most the last line. Damaged lines are skipped when reading.
 */
public class BatteryHistoryIOFile implements BatteryHistoryIO {
    private static final String HEADER =
            "Time,Event,UID,Name,Match,RestingVolts,MinVolts,EnergyWattHours,EnabledSeconds";
    private static final int COLUMNS = HEADER.split(",").length;
    private static final int EVENT_COLUMN = 1;
    private static final int UID_COLUMN = 2;
    private static final int ENABLED_SECONDS_COLUMN = 8;

    private final Path file;
    private String lastUid = "";
    private double lastEnabledSeconds = 0.0;

    /**
     * Writes on its own thread. Flash storage can take many milliseconds, and the robot is disabled
     * for a moment between auto and teleop, when a slow loop would hurt.
     */
    private final ExecutorService writer = Executors.newSingleThreadExecutor(
            Thread.ofPlatform().name("BatteryHistory").daemon().factory());

    /**
     * Opens the history and reads what happened before this boot.
     *
     * @param file the CSV file, created on the first write if it doesn't exist
     */
    public BatteryHistoryIOFile(Path file) {
        this.file = file;
        if (!Files.exists(file)) {
            return;
        }
        try {
            // Reading as ISO-8859-1 can't fail on a damaged line, and the columns used are ASCII
            readLastBattery(Files.readAllLines(file, StandardCharsets.ISO_8859_1));
        } catch (IOException e) {
            reportFailure("read", e);
        }
    }

    @Override
    public void updateInputs(BatteryHistoryInputs inputs) {
        inputs.lastUid = lastUid;
        inputs.lastEnabledSeconds = lastEnabledSeconds;
    }

    @Override
    public void append(Entry entry) {
        // The robot's clock is wrong until it hears from the Driver Station
        String time = RobotController.isSystemTimeValid()
                ? Instant.now().truncatedTo(ChronoUnit.SECONDS).toString()
                : "unknown";
        String line = String.join(
                ",",
                time,
                entry.event().name(),
                clean(entry.uid()),
                clean(entry.name()),
                clean(entry.match()),
                format(entry.restingVolts()),
                format(entry.minVolts()),
                format(entry.energyWattHours()),
                format(entry.enabledSeconds()));
        writer.execute(() -> write(line));
    }

    /** Finishes any writes in progress. The robot never needs this, but tests do. */
    void close() {
        writer.close();
    }

    private void write(String line) {
        try {
            boolean isNew = !Files.exists(file) || Files.size(file) == 0;
            if (isNew && file.getParent() != null) {
                Files.createDirectories(file.getParent());
            }
            // Starting with the line break keeps this line separate from one that was cut off.
            // SYNC waits until it is really on disk, since power is often cut soon after a match.
            Files.writeString(
                    file,
                    (isNew ? HEADER : "") + "\n" + line,
                    StandardOpenOption.CREATE,
                    StandardOpenOption.APPEND,
                    StandardOpenOption.SYNC);
        } catch (IOException e) {
            reportFailure("write", e);
        }
    }

    /**
     * Adds up how long the last battery was used since it was put in. It may have been through
     * several boots, so this covers every line at the end of the file with the same UID.
     */
    private void readLastBattery(List<String> lines) {
        double finishedBootsSeconds = 0.0;
        double thisBootSeconds = 0.0;
        for (String line : lines) {
            String[] columns = line.split(",", -1);
            double enabledSeconds;
            try {
                enabledSeconds = Double.parseDouble(columns[ENABLED_SECONDS_COLUMN]);
            } catch (ArrayIndexOutOfBoundsException | NumberFormatException e) {
                continue; // the header, a blank line, or a line cut off by losing power
            }
            if (columns.length != COLUMNS) {
                continue;
            }

            if (!columns[UID_COLUMN].equals(lastUid)) {
                lastUid = columns[UID_COLUMN];
                finishedBootsSeconds = 0.0;
                thisBootSeconds = 0.0;
            } else if (columns[EVENT_COLUMN].equals(Event.BOOT.name())) {
                finishedBootsSeconds += thisBootSeconds;
            }
            thisBootSeconds = enabledSeconds;
        }
        lastEnabledSeconds = finishedBootsSeconds + thisBootSeconds;
    }

    /** Removes characters that would break the CSV. */
    private static String clean(String text) {
        return text.replaceAll("[,\"\\r\\n]", " ");
    }

    private static String format(double value) {
        return Double.isNaN(value) ? "" : String.format(Locale.ROOT, "%.2f", value);
    }

    private void reportFailure(String action, IOException e) {
        DriverStationErrors.reportWarning("Could not " + action + " battery history " + file + ": " + e, false);
    }
}
