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
import frc.lib.sensors.BatteryReader;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * Reads which battery is in the robot from the RFID tag stuck on it, logs how that battery is doing,
 * and warns if it looks like nobody swapped it after the last match.
 */
public class Battery implements Mechanism {
    private static final String NAME = BatteryConstants.NAME;

    private final BatteryReader reader;
    private final BatteryHistoryIO history;
    private final BatteryHistoryInputsAutoLogged historyInputs = new BatteryHistoryInputsAutoLogged();
    private final DoubleSupplier energyWattHours;
    private final BatteryUsage usage = new BatteryUsage();

    private final Alert reusedAlert = new Alert(NAME + "_reused", "", Level.MEDIUM);
    private boolean bootRecorded = false;
    private boolean closed = false;

    /**
     * Constructs the Battery subsystem.
     *
     * @param io the serial port the RFID reader is on
     * @param history where battery usage is remembered between boots
     * @param energyWattHours supplies the energy the robot has used since it turned on
     */
    public Battery(SerialIO io, BatteryHistoryIO history, DoubleSupplier energyWattHours) {
        reader = new BatteryReader(NAME, io, BatteryConstants.READ_TIMEOUT);
        this.history = history;
        this.energyWattHours = energyWattHours;

        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    /** Talks to the RFID reader and logs the result. Runs every loop via the scheduler. */
    public void periodic() {
        if (closed) {
            return; // the scheduler has no way to remove a periodic, so it keeps calling this
        }
        reader.periodic();
        history.updateInputs(historyInputs);
        Logger.processInputs(NAME + "/History", historyInputs);

        boolean justDisabled =
                usage.update(RobotState.isEnabled(), RobotController.getBatteryVoltage(), Timer.getTimestamp());
        updateHistory(justDisabled);
        updateReusedAlert();

        Logger.recordOutput(NAME + "/RestingVoltageVolts", usage.getRestingVolts());
        Logger.recordOutput(NAME + "/MinVoltageVolts", usage.getMinVolts());
        Logger.recordOutput(NAME + "/EnabledSeconds", usage.getEnabledSeconds());
        Logger.recordOutput(NAME + "/EnergyWattHours", energyWattHours.getAsDouble());
    }

    /**
     * The name of the battery in the robot.
     *
     * @return the battery name, or empty if its tag hasn't been read or has no name on it
     */
    public Optional<String> getBatteryName() {
        return reader.getBatteryName();
    }

    /** Releases the serial port and alerts, so tests can make another Battery. */
    void close() {
        closed = true;
        reader.close();
        reusedAlert.close();
    }

    private void updateHistory(boolean justDisabled) {
        if (reader.getUid().isEmpty()) {
            return;
        }
        // Wait for the name if we can, but don't miss the battery if the match is starting
        if (!bootRecorded && (reader.isFinished() || usage.hasBeenEnabled())) {
            bootRecorded = true;
            appendHistory(BatteryHistoryIO.Event.BOOT);
        }
        if (justDisabled) {
            appendHistory(BatteryHistoryIO.Event.DISABLED);
        }
    }

    private void appendHistory(BatteryHistoryIO.Event event) {
        history.append(new BatteryHistoryIO.Entry(
                event,
                reader.getUid().orElse(""),
                reader.getBatteryName().orElse(""),
                describeMatch(),
                usage.getRestingVolts(),
                usage.getMinVolts(),
                energyWattHours.getAsDouble(),
                usage.getEnabledSeconds()));
    }

    private static String describeMatch() {
        if (!RobotState.isFMSAttached()) {
            return "";
        }
        return MatchState.getEventName() + " " + MatchState.getMatchType() + " " + MatchState.getMatchNumber();
    }

    /** Warns until the robot is enabled; after that it's too late to swap. */
    private void updateReusedAlert() {
        boolean sameBattery =
                reader.getUid().filter(historyInputs.lastUid::equals).isPresent();
        boolean wasUsed = historyInputs.lastEnabledSeconds >= BatteryConstants.USED_THRESHOLD.in(Seconds);

        reusedAlert.setText(String.format(
                "%s: %s already ran for %.0f s and was not swapped. Ignore if it was recharged",
                NAME, reader.getBatteryName().orElse("this battery"), historyInputs.lastEnabledSeconds));
        reusedAlert.set(sameBattery && wasUsed && !usage.hasBeenEnabled());
    }
}
