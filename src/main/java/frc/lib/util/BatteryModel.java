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
    *
    * This is the starting voltage of a fully charged battery with no load at t = 0.
    *
    * Set this field manually as desired to simulate various electrical performances.
    */
    private static final double BATTERY_STARTING_VOLTAGE_VOLTS = 12.0;

    /**
    * Battery nominal internal resistance to simulate in Ohms.

    * This is the starting internal resistance of the battery between the driving battery
    * terminal and the load at t = 0. This value represents purely mechanical resistance to 
    * electrical flow and is used to calculate Ohmic drop under load. An additonal chemical 
    * resistance to electrical flow is experienced due to electrochemical polarization and
    * that value is modulated by {@link #POLARIZATION_RESISTANCE_OHMS}.
    *
    * Set this field manually as desired to simulate various electrical performances.
    */
    private static final double BATTERY_STARTING_RESISTANCE_OHMS = 0.011;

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
    private static final double BATTERY_CAPACITY_AH = 18.0;

    /*
     * The initial state of charge of the battery.
     *
     * This represents the fraction of the battery capacity that is realized at t = 0.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double INITIAL_SOC = 1.0;

    /*
     * The open-circuit voltage of the battery at SOC = 0 (Volts).
     *
     * This represents the open-circuit voltage of a "fully-decayed" battery, with no available
     * operational charge remaining.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double ZERO_SOC_VOLTAGE = 10.5;

    /*
     * The critical SOC of the battery (unitless).
     *
     * This represents the SOC below which the battery begins to become unhealthy, culminating
     * in SOC = 0. Below this critical value, the internal resistance of the battery increases
     * drastically.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double CRITICAL_SOC = 0.3;

    /*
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

    /*
     * The electrochemical polarization voltage drop (i.e. overpotential) time constant (seconds).
     *
     * This is the time constant associated with electrochemical polarization, as quantified by
     * a 1-RC Thevenin parallel RC model of overpotential. Larger values of this parameter result
     * in longer time to max theoretical overpotential (I * R_p) and longer time to recover back
     * to baseline.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double POLARIZATION_TIME_CONSTANT_SECONDS = 15;

    /**
     * The electrochemical polarization resistance (Ohms).
     *
     * This is the chemical resistance to electrical flow associated with electrochemical polarization after 
     * steady-state conditions have been reached (i.e. after a sufficient number of time constants defined by 
     * {@link #POLARIZATION_TIME_CONSTANT_SECONDS} have passed). This value is often much smaller than 
     * {@link #BATTERY_STARTING_RESISTANCE_OHMS}, which is attributable to mechanical resistance and is used 
     * to calculate Ohmic drop.
     *
     * Set this field manually as desired to simulate various electrical performances.
     */
    private static final double POLARIZATION_RESISTANCE_OHMS = 0.004;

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

    /**
     * The current state of charge of the battery.
     *
     * This represents the fraction of the battery capacity that is currently realized.
     *
     * Set programmatically by {@link #calculateNewStateOfCharge()} and should be
     * initialized to {@link #INITIAL_SOC}.
     */
    private static double currentSoc = INITIAL_SOC;

    /**
     * The current open-circuit voltage of the battery.
     *
     * This represents the baseline voltage that can be provided by the battery after accounting
     * for voltage decay due to reduction in SOC.
     *
     * Set programmatically by {@link #calculateNewOpenCircuitVoltage()} and should be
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
     * Set programmatically by
     */
    private static double batteryCurrentInternalResistanceOhms = BATTERY_STARTING_RESISTANCE_OHMS;

    // Controller loop time
    private static double lastTimeSeconds = 0.0;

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
     * accumulated through {@link #addCurrentLoad} calls from each simulated actuator's periodic.
     * Uses {@link RoboRioSim#setVInVoltage(double)} to set the simulated battery voltage, which
     * can then be retrieved with the {@link org.wpilib.system.RobotController#getBatteryVoltage()}
     * method. This function assumes a nominal voltage of {@link #BATTERY_STARTING_VOLTAGE_VOLTS} and
     * a resistance {@link #BATTERY_STARTING_RESISTANCE_OHMS}.
     */
    public static void setSimulatedBatteryLoadedVoltage() {
        double dt = returnDeltaTime();

        calculateNewStateOfCharge();
        calculateNewOpenCircuitVoltage();
        calculateNewInternalResistance();
        // TO-DO
    }

    /**
     * TO-DO
     */
    private static void calculateNewStateOfCharge() {
        currentSoc = currentSoc - (simCurrentSumAmps * returnDeltaTime()) / (3600.0 * BATTERY_CAPACITY_AH);
    }

    /**
     * TO-DO
     */
    private static void calculateNewOpenCircuitVoltage() {
        batteryCurrentVoltageVolts = BATTERY_STARTING_VOLTAGE_VOLTS * currentSoc + ZERO_SOC_VOLTAGE * (1 - currentSoc);
    }

    /**
     * TO-DO
     */
    private static void calculateNewInternalResistance() {
        batteryCurrentInternalResistanceOhms = currentSoc < CRITICAL_SOC
                ? batteryCurrentInternalResistanceOhms * CRITICAL_SOC_RESISTANCE_FACTOR
                : batteryCurrentInternalResistanceOhms;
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
     * existing current draw and the time-history of polarization.
     *  
     * @param dt The time elapsed since the last update to overpotential. 
     * 
     * @return
     */
    private static double calculateOverpotential(double dt) {
        return 0.0;
    }

    private static void zeroCurrents() {
        simCurrentSumAmps = 0.0;
    }

    private static double returnDeltaTime() {
        double now = RobotController.getMeasureTime().in(Seconds);
        if (lastTimeSeconds == 0.0) {
            lastTimeSeconds = now;
            return Constants.LOOP_PERIOD.in(Seconds);
        }
        double dt = now - lastTimeSeconds;
        lastTimeSeconds = now;
        return dt;
    }
}
