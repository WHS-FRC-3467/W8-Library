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

import static org.wpilib.units.Units.Seconds;

import frc.robot.Constants;
import lombok.AccessLevel;
import lombok.NoArgsConstructor;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;

/** A utility class that uses a first-order Thevenin model to represent a battery.
 *
 * <p>This model consists of a baseline open-circuit voltage, a fucntion of the battery's current coulombic retention or
 * state of charge (SOC), in series with a resistor representing voltage drop due to Ohmic effects and a parallel 1-RC circuit
 * representing voltage drop due to electrochemical polarization (also called overpotential).
 *
 * <p>Ohmic drop represents the immediate reduction in terminal voltage associated with electrical load due to Ohmic
 * effects and is immediately relieved upon removal of the load; electrochemical polarization represents the delayed
 * drop (and recovery) of voltage with that same load due to chemical reactions in the battery.
 *
 * As current is continuously drawn from a fully-charged battery (with SOC = 1), its coulombic retention (amp * hours) is reduced.
 * As this retention is reduced, the battery's open-circuit voltage is lowered. At SOC = 0, the battery is fully depleted; this state
 * is not associated with zero voltage (actually, it's often only ~ 2 - 3 V lower than nominal), but the battery's internal resistance
 * noticeably increases, thereby mimicing the performance of a dead battery.
 */
@NoArgsConstructor(access = AccessLevel.PRIVATE)
public final class BatteryModel {
    /**
     * Battery nominal voltage to simulate in Volts.
     *
     * This is the starting voltage of a fully charged battery with no load at t = 0.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double BATTERY_STARTING_VOLTAGE_VOLTS = 12.0;

    /**
     * Battery nominal internal resistance to simulate in Ohms.
     *
     * <p>This is the starting internal resistance of the battery between the driving battery
     * terminal and the load at t = 0. This value represents purely Ohmic resistance to electrical
     * flow and is used to calculate the Ohmic drop under load.
     *
     * <p>An additonal <i>chemical</i> resistance to electrical flow is experienced due to electrochemical
     * polarization and that value is separately modulated by {@link #POLARIZATION_RESISTANCE_OHMS}.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double BATTERY_STARTING_RESISTANCE_OHMS = 0.011;

    /**
     * Regeneration efficiency (unitless).
     *
     * This is the efficiency of bus regeneration (i.e. the fraction of regenerative supply
     * current that serves to reduce battery sag). Notably this value is often quite low, as
     * heat generation and other inefficiencies with driving current backwards limit the process.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double BUS_REGENERATION_EFFICIENCY = 0.25;

    /**
     * The coulombic capacity of the battery (Amp-hours).
     *
     * This is how much charge the battery holds and is a function of the battery itself and
     * the charging procedure.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double BATTERY_CAPACITY_AH = 18.0;

    /**
     * The open-circuit voltage of the battery at state of charge = 0 (Volts).
     *
     * This represents the open-circuit voltage of a "fully-decayed" battery, with no available
     * operational charge remaining.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double ZERO_SOC_VOLTAGE = 10.5;

    /**
     * The critical SOC of the battery (unitless).
     *
     * This represents the fraction of operational charge remaining below which the battery begins to
     * become unhealthy, culminating in SOC = 0. Below this critical value, the internal resistance of
     * the battery increases drastically.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double CRITICAL_SOC = 0.3;

    /**
     * Factor (> 1) of internal resistance increase at SOC = 0 (unitless).
     *
     * This represents the increase in internal resistance the battery experiences SOC < SOC_CRIT.
     * In actuality, this value is a function of the full range of SOC, relatively small until
     * SOC ~ 0.3, then relatively large SOC < ~ 0.3. For simplicity, this is reduced-order model
     * applies the resistance increase as a step function at SOC = CRITICAL_SOC.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double CRITICAL_SOC_RESISTANCE_FACTOR = 1.5;

    /**
     * The electrochemical polarization voltage drop (i.e. overpotential) time constant (seconds).
     *
     * <p>This is the time constant associated with electrochemical polarization, as quantified by
     * a 1-RC Thevenin parallel RC model of overpotential. Larger values of this parameter result
     * in longer time to max theoretical overpotential (I * R_p) and longer time to recover back
     * to baseline, even after current draw is removed.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double POLARIZATION_TIME_CONSTANT_SECONDS = 15;

    /**
     * The electrochemical polarization resistance (Ohms).
     *
     * <p>This is the chemical resistance to electrical flow associated with electrochemical polarization after
     * steady-state conditions have been reached (i.e. after a sufficient number of time constants defined by
     * {@link #POLARIZATION_TIME_CONSTANT_SECONDS} have passed). This value is often much smaller than
     * {@link #BATTERY_STARTING_RESISTANCE_OHMS}, which is attributable to mechanical resistance and is used
     * to calculate Ohmic drop.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double POLARIZATION_RESISTANCE_OHMS = 0.004;

    /**
     * The maximum voltage overhead the battery can experience.
     *
     * This represents the maximum premimum over {@link #BATTERY_STARTING_VOLTAGE_VOLTS} that the battery can
     * experience during any given robot loop as a result of regenerative bus currents.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static double MAXIMUM_VOLTAGE_OVERHEAD = 1.0;

    /**
     * The total accumulated signed supply-current load on the simulated battery.
     *
     * This field represents the total simulated supply current draw on the battery during this
     * robot loop, including contributions from the various actuators and drivebase. Positive
     * current represents draw and increases battery load; negative current represents regeneration
     * and decreases battery load.
     *
     * This field is set programmatically by the {@link #addCurrentLoad(double)} method.
     */
    private static double simCurrentSumAmps = 0.0;

    /**
     * The current state of charge of the battery.
     *
     * This represents the fraction of the battery capacity that is currently realized.
     *
     * Set programmatically by {@link #calculateNewStateOfCharge()} and should be
     * initialized to 1.0 (representing a fully charged battery).
     */
    private static double currentSoc = 1.0;

    /**
     * The current open-circuit voltage of the battery.
     *
     * <p>This represents the baseline (i.e. no load) voltage that can be provided by the battery after
     * accounting for voltage decay due to reduction in SOC. Voltage drops due to load, like Ohmic drop
     * and overpotential, are applied on top of this baseline value.
     *
     * <p>Set programmatically by {@link #calculateNewOpenCircuitVoltage()} and should be
     * initialized to {@link #BATTERY_STARTING_VOLTAGE_VOLTS}.
     */
    private static double batteryCurrentVoltageVolts = BATTERY_STARTING_VOLTAGE_VOLTS;

    /**
     * The current battery internal resistance.
     *
     * This represents the current internal resistance of the battery, which is idealized to be constant
     * until {@link #CRITICAL_SOC}, at which point it increases via step function by a factor of
     * {@link #CRITICAL_SOC_RESISTANCE_FACTOR}.
     *
     * Set programmatically by {@link #calculateNewInternalResistance()}.
     */
    private static double batteryCurrentInternalResistanceOhms = BATTERY_STARTING_RESISTANCE_OHMS;

    /**
     * The battery's current overpotential.
     *
     * This represents the battery's current voltage drop due to electrochemical polarization. This
     * value is a function of time with the time constant defined by {@link #POLARIZATION_TIME_CONSTANT_SECONDS} --
     * the larger this value is, the longer it takes for a fixed load to stabilize to (and recover from) its
     * steady-state overpotential.
     *
     * Set programmatically by {@link #updateOverpotential(double)}.
     */
    private static double overpotential = 0.0;

    // Controller loop time
    private static double lastTimeSeconds = Double.NaN;

    /**
     * Adds a mechanism's signed battery/supply current to the accumulator.
     *
     * <p>Positive current is treated as battery draw and increases battery sag. Negative current is
     * treated as regeneration to the bus and reduces sag. Callers should pass signed supply/battery
     * current, not torque/stator current.
     *
     * @param currentAmps signed supply current in Amps
     */
    public static void addCurrentLoad(double currentAmps) {
        simCurrentSumAmps += currentAmps;
    }

    /**
     * Set the simulated battery's loaded supply voltage by utilizing the total current load
     * accumulated through {@link #addCurrentLoad} calls from each simulated actuator's periodic.
     *
     * <p>Uses {@link RoboRioSim#setVInVoltage(double)} to set the simulated battery voltage, which
     * can then be retrieved with the {@link org.wpilib.system.RobotController#getBatteryVoltage()}
     * method.
     *
     * <p>This function models open-circuit voltage and internal resistance as a function of the battery's
     * state of charge; it models available (i.e. terminal) voltage as the resulting open-circuit
     * voltage modulated by two serial voltage drops: one from Ohmic effects and another from chemical
     * polarization.
     */
    public static void setSimulatedBatteryLoadedVoltage() {
        // Update the simulation boundaries
        double dt = returnDeltaTime();
        simCurrentSumAmps = simCurrentSumAmps < 0 ? simCurrentSumAmps * BUS_REGENERATION_EFFICIENCY :
        simCurrentSumAmps;

        // Update the battery's state
        calculateNewStateOfCharge(dt);
        calculateNewOpenCircuitVoltage();
        calculateNewInternalResistance();
        updateOverpotential(dt);

        // Calculate available (i.e. terminal) voltage to apply to the simulation
        double totalVoltageDropVolts = calculateOhmicDrop() + overpotential;
        RoboRioSim.setVInVoltage(Math.clamp(
                batteryCurrentVoltageVolts - totalVoltageDropVolts,
                0.0,
                BATTERY_STARTING_VOLTAGE_VOLTS + MAXIMUM_VOLTAGE_OVERHEAD));

        // Reset current accumulator for next loop
        zeroCurrents();
    }

    /**
     * Calcualte the battery's new state of charge (SOC).
     *
     * <p>Takes {@link #simCurrentSumAmps}, representing the supply current draw from this robot loop, and removes the
     * equivalent amount of charge from the battery's existing coulombic store. The remaining charge equals {@link #currentSoc}
     * multiplied by {@link #BATTERY_CAPACITY_AH}. Note that a negative {@link #simCurrentSumAmps} can increase the battery's
     * SOC.
     *
     * @param dt elapsed time since last model update
     *
     */
    private static void calculateNewStateOfCharge(double dt) {
        currentSoc = Math.clamp(currentSoc - (simCurrentSumAmps * dt) / (3600.0 * BATTERY_CAPACITY_AH), 0, 1);
    }

    /**
     * Alters the battery's baseline open-circuit voltage as a function of its newly-calculated state of charge.
     */
    private static void calculateNewOpenCircuitVoltage() {
        batteryCurrentVoltageVolts = BATTERY_STARTING_VOLTAGE_VOLTS * currentSoc + ZERO_SOC_VOLTAGE * (1 - currentSoc);
    }

    /**
     * Check to see if the battery's new state of charge has fallen below its critical value defined by
     * {@link #CRITICAL_SOC}. If so, step {@link #BATTERY_STARTING_RESISTANCE_OHMS} up by {@link #CRITICAL_SOC_RESISTANCE_FACTOR},
     * representing the increase in internal resistance the battery experiences at low SOC. This change will be reflected
     * in the calculated Ohmic drop via {@link #calculateOhmicDrop()}.
     */
    private static void calculateNewInternalResistance() {
        batteryCurrentInternalResistanceOhms = currentSoc < CRITICAL_SOC
                ? BATTERY_STARTING_RESISTANCE_OHMS * CRITICAL_SOC_RESISTANCE_FACTOR
                : BATTERY_STARTING_RESISTANCE_OHMS;
    }

    /**
     * Calculate the voltage drop of the battery due to Ohmic effects.
     *
     * @return The voltage drop due to Ohmic effects
     */
    private static double calculateOhmicDrop() {
        return simCurrentSumAmps * batteryCurrentInternalResistanceOhms;
    }

    /**
     * Calculate the voltage drop due to electrochemical polarization, which is a function of both
     * existing current draw and the time-history of polarization. This equation represents the
     * discrete analytical solution to a 1-RC Thevenin battery model's overpotential, assuming constant
     * current over dt.
     *
     * @param dt The time elapsed since the last update to overpotential
     *
     * @return The voltage drop due to chemical polarization
     */
    private static void updateOverpotential(double dt) {
        double time_decay = Math.exp(-dt / POLARIZATION_TIME_CONSTANT_SECONDS);
        overpotential =
                overpotential * time_decay + simCurrentSumAmps * POLARIZATION_RESISTANCE_OHMS * (1 - time_decay);
    }

    /**
     * Zero {@link #simCurrentSumAmps} to prepare for the next robot loop.
     */
    private static void zeroCurrents() {
        simCurrentSumAmps = 0.0;
    }

    /**
     * Returns the elapsed time since the last call to the method, estimating robot loop time. All
     * electrical parameters, including current, are assumed constant over this interval.
     *
     * @return the elapsed time since the last call to this method
     */
    private static double returnDeltaTime() {
        double now = RobotController.getMeasureTime().in(Seconds);
        if (Double.isNaN(lastTimeSeconds)) {
            lastTimeSeconds = now;
            return Constants.LOOP_PERIOD.in(Seconds);
        }
        double dt = now - lastTimeSeconds;
        lastTimeSeconds = now;
        if (dt <= 0) {
            return Constants.LOOP_PERIOD.in(Seconds);
        }
        return dt;
    }
}
