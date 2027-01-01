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

package frc.lib.physics;

import org.wpilib.simulation.SystemcoreSim;

/**
 * The robot's battery, and what happens when it can't keep up.
 *
 * <p>A battery's voltage drops as more current is drawn from it, and a little more for good as it
 * empties. If it drops too far the robot <b>browns out</b>: the controller turns every motor off for
 * a moment so that it doesn't lose power itself. Motors that are off in brake mode also brake hard,
 * so each brownout costs a driving robot about 1 m/s.
 *
 * <p>This is updated after every physics step rather than every robot loop. A motor at full voltage
 * draws less as soon as the voltage drops, and with the 20 ms delay of a robot loop between the two
 * they would chase each other up and down.
 */
public final class Battery {
    // How long the motors take to follow a brownout. Median of 110 brownouts in LOGS of the 2026 robot
    // with a roboRIO 2. How long Systemcore takes is not known yet.
    private static final double MOTORS_OFF_DELAY_SECONDS = 0.084;
    private static final double MOTORS_ON_DELAY_SECONDS = 0.05;

    // Braking motors give back some of what they take, as in BatteryModel
    private static final double REGENERATION_EFFICIENCY = 0.81;
    private static final double MAX_CHARGING_VOLTS = 0.5;

    // Only smooths numerical noise. In LOGS the voltage follows the current too quickly to see
    private static final double SMOOTHING_SECONDS = 0.01;

    private final double fullVolts;
    private final double resistanceOhms;
    private final double voltsPerAmpHour;
    private final double maxUsedAmpHours;

    private double usedAmpHours = 0.0;
    private double otherLoadAmps = 0.0;
    private double extraOhms = 0.0;
    private double voltage;
    private boolean brownedOut = false;
    private double secondsSinceChange = 0.0;
    private double replayedVolts = Double.NaN; // Not a number if nothing is replayed
    private boolean motorsEnabled = true;

    /**
     * Creates a full battery.
     *
     * @param fullVolts voltage when it is full, with nothing drawing current
     * @param resistanceOhms how much the voltage drops per amp: the battery and its wiring together
     * @param voltsPerAmpHour how much the voltage drops for good per amp hour used
     * @param maxUsedAmpHours stop emptying after this much, so that a long session in the simulator
     *     doesn't end with a dead battery
     */
    public Battery(double fullVolts, double resistanceOhms, double voltsPerAmpHour, double maxUsedAmpHours) {
        this.fullVolts = fullVolts;
        this.resistanceOhms = resistanceOhms;
        this.voltsPerAmpHour = voltsPerAmpHour;
        this.maxUsedAmpHours = maxUsedAmpHours;
        voltage = fullVolts;
    }

    /**
     * Moves time forward.
     *
     * @param motorAmps what all motors together draw from the battery; negative if they charge it
     * @param seconds how much time passes
     */
    synchronized void update(double motorAmps, double seconds) {
        double amps = (motorAmps > 0.0 ? motorAmps : REGENERATION_EFFICIENCY * motorAmps) + otherLoadAmps;
        usedAmpHours = Math.clamp(usedAmpHours + amps * seconds / 3600.0, 0.0, maxUsedAmpHours);

        double restVolts = fullVolts - usedAmpHours * voltsPerAmpHour;
        double loadedVolts =
                Math.clamp(restVolts - amps * (resistanceOhms + extraOhms), 0.0, restVolts + MAX_CHARGING_VOLTS);
        if (Double.isNaN(replayedVolts)) {
            voltage += (loadedVolts - voltage) * seconds / (seconds + SMOOTHING_SECONDS);
        } else {
            voltage = replayedVolts;
        }

        updateBrownout(seconds);
    }

    private void updateBrownout(double seconds) {
        // The same settings that robot code can change with RobotController.setBrownoutVoltages
        boolean tooLow = voltage
                < (brownedOut ? SystemcoreSim.getBrownoutRecoveryVoltage() : SystemcoreSim.getBrownoutVoltage());
        if (tooLow != brownedOut) {
            brownedOut = tooLow;
            secondsSinceChange = 0.0;
        }
        secondsSinceChange += seconds;
        if (secondsSinceChange >= (brownedOut ? MOTORS_OFF_DELAY_SECONDS : MOTORS_ON_DELAY_SECONDS)) {
            motorsEnabled = !brownedOut;
        }
    }

    /** Returns the voltage that motors get right now. */
    public synchronized double getVoltage() {
        return voltage;
    }

    /** Returns whether the voltage dropped so far that motors are, or soon will be, turned off. */
    public synchronized boolean isBrownedOut() {
        return brownedOut;
    }

    /** Returns false while a brownout keeps the motors turned off. */
    public synchronized boolean areMotorsEnabled() {
        return motorsEnabled;
    }

    /** Returns how much has been used, in amp hours. */
    public synchronized double getUsedAmpHours() {
        return usedAmpHours;
    }

    /**
     * Makes it as empty as if this much had been used, for example to practice the end of a match.
     *
     * @param ampHours how much has been used
     */
    public synchronized void setUsedAmpHours(double ampHours) {
        usedAmpHours = Math.clamp(ampHours, 0.0, maxUsedAmpHours);
    }

    /**
     * Makes the voltage drop more per amp, like an old battery or a loose connection.
     *
     * @param ohms resistance on top of the battery's own; 0 for none
     */
    public synchronized void setExtraResistance(double ohms) {
        extraOhms = ohms;
    }

    /**
     * Uses a voltage from a log instead of calculating one. A log's voltage already includes the drop
     * from the current. Brownouts still turn motors off.
     *
     * @param volts the voltage until this is called again, or NaN to calculate it again
     */
    public synchronized void replayVoltage(double volts) {
        replayedVolts = volts;
    }

    /**
     * Adds a load that isn't one of the model's motors, such as lights.
     *
     * @param amps how much it draws, until this is called again
     */
    public synchronized void setOtherLoad(double amps) {
        otherLoadAmps = amps;
    }
}
