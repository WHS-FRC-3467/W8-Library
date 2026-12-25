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

import lombok.AccessLevel;
import lombok.NoArgsConstructor;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;

import frc.robot.Constants;

/** A utility class simulating a battery. 
 * 
 * This class models a battery as a baseline open-circuit voltage source (which is a function of the battery's 
 * current state of charge [SOC]) in series with a resistor representing voltage drop due to ohmic effects and 
 * a parallel 1-RC circuit (i.e. simple Thevenin model) representing voltage drop due to electrochemical
 * polarization (also called overpotential). 
 * 
 * Ohmic drop represents the immediate reduction in terminal voltage associated with electrical load due to ohmic 
 * effects and is immediately relieved upon removal of the load; electrochemical polarization represents the delayed 
 * drop (and recovery) of voltage with that same load due to chemical reactions in the battery.
 * 
 * As current is continuously drawn from a fully-charged battery (with SOC = 1), its coulombic capacity (described by 
 * a specification in amp * hours) is degraded. As this capacity is degraded, the battery's open-circuit voltage is reduced. 
 * At SOC = 0, the battery is fully depleted -- this state is not associated with zero voltage (actually, it's often only 
 * ~ 2 - 3 V lower than nominal), but the battery's internal resistance skyrockets, thereby mimicing the performance of a 
 * dead battery. Further draw on a battery in this state often induces permanent damage to the circuit. 
 */

@NoArgsConstructor(access = AccessLevel.PRIVATE)
public final class BatteryModel {
    /*
     * Battery nominal voltage to simulate in Volts.

     * This is the starting voltage of a fully charged battery with no load at t = 0.
     * 
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double BATTERY_NOMINAL_VOLTAGE_VOLTS = 12.0;

    /*
     * Battery nominal internal resistance to simulate in Ohms.

     * This is the starting internal resistance of the battery between the driving battery 
     * terminal and the load at t = 0.
     * 
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double BATTERY_INTERNAL_RESISTANCE_OHMS = 0.011;

    /*
     * Regeneration efficiency (unitless).

     * This is the efficiency of bus regeneration (i.e. the fraction of regenerative supply
     * current that serves to reduce battery sag).
     * 
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double BUS_REGENERATION_EFFICIENCY = 0.81;

    /*
     * The coulombic capacity of the battery (Amp-hours).

     * This is how much charge the battery holds and is a function of the battery and
     * charging procedure.
     * 
     * Set this field manually as desired to simulate various electrical performances.
     */
    private final static double BATTERY_CAPACITY_AH = 18.0;

    /*
     * The initial state of charge of the battery.

     * This represents the fraction of the battery capacity that is realized at t = 0.
     * 
     * Set this field manually as desired to simulate various electrical performances.
     */
    private final static double INITIAL_SOC = 1.0;

    /**
     * The open-circuit voltage of the battery at SOC = 0 (Volts).
     * 
     * This represents the open-circuit voltage of a "fully-decayed" battery, with no available 
     * operational charge remaining. 
     * 
     * Set this field manually as desired to simulate various electrical performances.
     */
    private final static double ZERO_SOC_VOLTAGE = 10.5;

    /**
     * The critical SOC of the battery (unitless).
     * 
     * This represents the SOC below which the battery begins to become unhealthy, culminating
     * in SOC = 0. Below this critical value, the internal resistance of the battery increases
     * drastically.
     * 
     * Set this field manually as desired to simulate various electrical performances.
     */
    private final static double CRITICAL_SOC = 0.3;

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
    private final static double CRITICAL_SOC_RESISTANCE_FACTOR = 1.5;

    /*
     * The electrochemical polarization voltage drop (i.e. overpotential) time constant (seconds).

     * This is the time constant associated with electrochemical polarization, as quantified by
     * a 1-RC Thevenin parallel RC model of overpotential. Larger values of this parameter result
     * in longer time to max theoretical overpotential (I * Rp) and longer time to recover back
     * to baseline.
     * 
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double POLARIZATION_TIME_CONSTANT = 15;

    /*
     * The battery model's time constant (s).
     * This is the time constant of the LPF applied to the fully-sagged battery voltage,
     * providing a reduced-order approximation of battery/bus inductive resistance
     * and thereby preventing unrealistically abrupt voltage changes in simulation. 
     * Higher values represent less abrupt voltage changes from battery sag.
     * 
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double BATTERY_VOLTAGE_TIME_CONSTANT_SECONDS = 0.10;

    /**
     * The accumulated signed supply-current load on the simulated battery. 
     * 
     * This field is set programmatically by the {@link #addCurrentLoad(double)} method.
     */
    private static double simCurrentSumAmps = 0.0;

    // Controller loop time
    private static final double LOOP_TIME_SECONDS = Constants.LOOP_PERIOD.in(Seconds);

    // Maximum regenerative overvoltage above nominal battery voltage
    private static final double BATTERY_NOMINAL_VOLTAGE_OVERHEAD_VOLTS = 0.5;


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
        double correctedCurrentAmps = currentAmps < 0 ? BUS_REGENERATION_EFFICIENCY * currentAmps : currentAmps;
        simCurrentSumAmps += correctedCurrentAmps;
    }

    /**
     * Set the simulated battery's loaded supply voltage by utilizing the total current load
     * accumulated through {@link #addCurrentLoad} calls from each simulated actuator's and drive
     * module's periodic. Uses {@link RoboRioSim#setVInVoltage(double)} to set the simulated battery
     * voltage, which can then be retrieved with the {@link
     * org.wpilib.system.RobotController#getBatteryVoltage()} method. This function assumes a
     * nominal voltage of {@link #BATTERY_NOMINAL_VOLTAGE_VOLTS} and a resistance {@link
     * #BATTERY_INTERNAL_RESISTANCE_OHMS}.
     */
    public static void setSimulatedBatteryLoadedVoltage() {
        // Calculate the target loaded battery voltage based on the nominal voltage, internal
        // resistance, and total current draw
        double targetLoadedBatteryVoltageVolts = calculateDefaultBatteryLoadedVoltage(
                BATTERY_NOMINAL_VOLTAGE_VOLTS, BATTERY_INTERNAL_RESISTANCE_OHMS, simCurrentSumAmps);
        // LPF the battery voltage to avoid sudden jumps in voltage when the current draw changes
        double alpha = LOOP_TIME_SECONDS / (LOOP_TIME_SECONDS + BATTERY_VOLTAGE_TIME_CONSTANT_SECONDS);
        double previousVoltageVolts = RobotController.getBatteryVoltage();
        double filteredVoltageVolts =
                previousVoltageVolts + alpha * (targetLoadedBatteryVoltageVolts - previousVoltageVolts);
        RoboRioSim.setVInVoltage(filteredVoltageVolts);
        zeroCurrents();
    }

    /**
     * Calculates the loaded battery voltage based on the nominal voltage, internal resistance, and
     * current draw.
     *
     * @param nominalVoltageVolts Nominal voltage of the battery in volts (e.g., 12V for a standard
     *     FRC battery)
     * @param resistanceOhms Internal resistance of the battery in ohms (e.g., 0.011 Ohms for a
     *     typical new FRC battery, up to 0.025 Ohms for an aged battery)
     * @param currentAmps Total current draw from the battery in amps (positive for draw, negative
     *     for regen)
     * @return The loaded battery voltage in volts after accounting for voltage sag due to current
     *     draw
     */
    private static double calculateDefaultBatteryLoadedVoltage(
            double nominalVoltageVolts, double resistanceOhms, double currentAmps) {
        double voltageSagVolts = currentAmps * resistanceOhms;
        double targetLoadedBatteryVoltage = nominalVoltageVolts - voltageSagVolts;
        // Limit regenerative overvoltage above nominal and prevent voltage from falling below zero
        return Math.clamp(
                targetLoadedBatteryVoltage, 0.0, nominalVoltageVolts + BATTERY_NOMINAL_VOLTAGE_OVERHEAD_VOLTS);
    }

    private static void zeroCurrents() {
        simCurrentSumAmps = 0.0;
    }

    // TO-DO: simplified time-stepping model from derivation in notes & docs
}
