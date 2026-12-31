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

package frc.lib.io.motor;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import frc.lib.util.PID;
import java.util.function.Consumer;
import lombok.AllArgsConstructor;
import lombok.Getter;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

/**
 * Standardized interface for motor controllers used in FRC. Supports multiple control modes and
 * telemetry reporting.
 */
public interface MotorIO<ConfigType> extends AutoCloseable {

    @Getter
    @AllArgsConstructor
    public enum PIDSlot {
        SLOT_0(0),
        SLOT_1(1),
        SLOT_2(2);

        public final int num;
    }

    public enum ControlType {
        COAST,
        BRAKE,
        VOLTAGE,
        CURRENT,
        DUTYCYCLE,
        POSITION,
        VELOCITY
    }

    /**
     * Motor inputs class carrying information including motor telemetry, control variables,
     * configuration/parameters. Configuration/parameters (e.g. rotorToMechanismRatio) are
     * continuously written to the inputs structure by the MotorIO implementation despite being
     * static metadata. This is because raw getters in the IO layer may not be consistent with
     * replay.
     */
    @AutoLog
    abstract class MotorIOInputs {
        /** Whether the motor is connected. */
        public boolean connected = false;

        /** Mechanism position. */
        public Angle position = Radians.of(0.0);

        /** Mechanism velocity. */
        public AngularVelocity velocity = RadiansPerSecond.of(0.0);

        /** Motor supply (bus) voltage. Approximately applies to all motors in the motor group. */
        public Voltage supplyVoltage = Volts.of(0.0);

        /**
         * Motor applied (output) voltage. Approximately applies to all motors in the motor group.
         */
        public Voltage appliedVoltage = Volts.of(0.0);

        /** Total supply current to the motor. Only applies to the leader of the motor group. */
        public Current supplyCurrent = Amps.of(0.0);

        /**
         * Torque-producing (stator) current through the motor. Only applies to the leader of the
         * motor group.
         */
        public Current torqueCurrent = Amps.of(0.0);

        /** Motor temperature in degrees. Approximately applies to all motors in the motor group. */
        public Temperature temperature = Celsius.of(0.0);

        /** Error in mechanism position. */
        public Angle positionError = Rotations.zero();

        /** Error in mechanism velocity. */
        public AngularVelocity velocityError = RotationsPerSecond.zero();

        /** Active trajectory mechanism position in rotations */
        public Angle activeTrajectoryPosition = Rotations.zero();

        /** Active trajectory mechanism velocity in rotations per second. */
        public AngularVelocity activeTrajectoryVelocity = RotationsPerSecond.zero();

        /** Goal mechanism position. */
        public Angle goalPosition = Rotations.zero();

        /** Goal mechanism velocity. */
        public AngularVelocity goalVelocity = RotationsPerSecond.zero();

        /** Current control type. */
        public ControlType controlType = ControlType.BRAKE;

        /** The number of motors associated with the motor object (leader + all followers). */
        public int numberOfMotors = 1;

        /** The ratio of motor rotor rotations to feedback sensor rotations. */
        public double rotorToSensorRatio = 1.0;

        /** The ratio of feedback sensor rotations to mechanism output rotations. */
        public double sensorToMechanismRatio = 1.0;

        /**
         * The ratio of motor rotor rotations to mechanism output rotations. Equal to
         * rotorToSensorRatio * sensorToMechanismRatio.
         */
        public double rotorToMechanismRatio = 1.0;

        /** The motor's torque constant Kt ((N*m)/A). Returns -1.0 when a Kt is not set. */
        public double motorTorqueConstant = -1.0;

        /** The motor's effective current limit. Returns -1.0 when a limit is not set */
        public double effectiveCurrentLimit = -1.0;

        /** False if any motor in the group reports trouble communicating over CAN. */
        public boolean canGood = true;

        /** True if any follower can't find its leader, which means it isn't helping. */
        public boolean followerMissingLeader = false;
    }

    /**
     * Updates the provided {@link MotorIOInputs} instance with the latest sensor readings and motor
     * configuration metadata such as motor count, gearing, and torque constant. If the sensor is
     * not connected, it populates the fields with default values.
     *
     * @param inputs The structure to populate with updated sensor values.
     */
    public default void updateInputs(MotorIOInputs inputs) {}

    /** Sets the motor to coast mode. */
    public default void runCoast() {}

    /** Sets the motor to brake mode. */
    public default void runBrake() {}

    /**
     * Runs the motor using direct voltage control.
     *
     * @param voltage Desired voltage output.
     */
    public default void runVoltage(Voltage voltage) {}

    /**
     * Runs the motor with a specified current output.
     *
     * @param current Desired torque-producing current.
     */
    public default void runCurrent(Current current) {}

    /**
     * Runs the motor with a specified current output and duty cycle.
     *
     * @param current Desired torque-producing current.
     * @param dutyCycle Desired dutycycle of current output, limiting top speed
     */
    public default void runCurrent(Current current, double dutyCycle) {}

    /**
     * Runs the motor using duty cycle (percentage of available voltage).
     *
     * @param dutyCycle Fractional output between -1 and 1.
     */
    public default void runDutyCycle(double dutyCycle, boolean ignoringSoftLimits) {}

    /**
     * Runs the motor to a specific position.
     *
     * @param position Target position.
     * @param slot PID slot index.
     */
    public default void runPosition(Angle position, PIDSlot slot) {}

    /**
     * Runs the motor to a specific position using a Motion Magic-style profiled position request
     * with the provided cruise velocity and acceleration.
     *
     * <p>Implementations may either:
     *
     * <ul>
     *   <li>embed the cruise velocity and acceleration directly in a dynamic control request (if
     *       supported by the underlying controller), or
     *   <li>apply the cruise velocity and acceleration to the controller's Motion Magic
     *       configuration before issuing the request.
     * </ul>
     *
     * <p>Callers must not assume that the motor controller's Motion Magic configuration remains
     * unchanged after this call.
     *
     * @param position Target position.
     * @param slot PID slot index.
     * @param cruiseVelocity Motion Magic cruise velocity to use for the motion profile.
     * @param acceleration Motion Magic acceleration to use for the motion profile.
     */
    public default void runPosition(
            Angle position, PIDSlot slot, AngularVelocity cruiseVelocity, AngularAcceleration acceleration) {}

    /**
     * Runs the motor to a specific position without a motion profile.
     *
     * @param position Target position.
     * @param slot PID slot index.
     */
    public default void runUnprofiledPosition(Angle position, PIDSlot slot) {}

    /**
     * Runs the motor at a target velocity.
     *
     * @param velocity Desired velocity.
     * @param slot PID slot index.
     */
    public default void runVelocity(AngularVelocity velocity, PIDSlot slot) {}

    /**
     * Runs the motor at a target velocity using a Motion Magic velocity request that ramps to the
     * target velocity using the provided Motion Magic acceleration.
     *
     * @param velocity Desired velocity.
     * @param acceleration Motion Magic acceleration used to ramp to target velocity.
     * @param slot PID slot index.
     */
    public default void runVelocity(AngularVelocity velocity, AngularAcceleration acceleration, PIDSlot slot) {}

    /**
     * Sets the motor's internal encoder to interpret the current mechanism position as "position".
     * For example, if you call MotorIO.setEncoderPosition(Rotations.of(0.0)), the motor's internal
     * encoder will read the current mechanism position as zero.
     *
     * @param position The new encoder reading for the current mechanism position.
     */
    public default void setEncoderPosition(Angle position) {}

    /**
     * Updates one PID slot on the motor
     *
     * @param slot The slot to update
     * @param pid The PID to set
     */
    public default void setPID(PIDSlot slot, PID pid) {}

    /**
     * Modifies the motor configuration and applies it asynchronously.
     *
     * <ul>
     *     <li> The apply is asynchronous, so the new config is not live when
     *              this returns, and failures are only logged.
     *     <li> Each call queues a full config apply for the leader and every
     *              follower on a single thread. It shouldn't be called every
     *              loop, or the queue backs up and delays later updates such as
     *              Motion Magic changes.
     *     <li> The consumer shouldn't keep a reference to the config object.
     * </ul>
     *
     * @param modifier a consumer intended to modify the config in-place
     */
    public default void reconfigure(Consumer<ConfigType> modifier) {}

    /**
     * Updates the motor supply current limit. Implementations use the fastest method the hardware
     * supports, so this is safe to call in response to a brownout, but should only be called when the
     * limit changes.
     *
     * @param currentLimit Desired supply current limit.
     */
    public default void setSupplyCurrentLimit(Current currentLimit) {}

    @Override
    public default void close() {}
}
