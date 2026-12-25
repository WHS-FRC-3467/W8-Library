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

package frc.lib.swerve;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.lib.actuators.flywheel.FlywheelActuator;
import frc.lib.actuators.rotary.RotaryActuator;
import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.io.odometry.ModuleOdometryIO;
import frc.lib.io.odometry.ModuleOdometryIOInputsAutoLogged;
import frc.lib.util.PowerProfiler;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * One swerve module: a drive actuator (wheel velocity), a steer actuator (module angle) and a source
 * of high-frequency odometry samples.
 *
 * <p>The drive actuator is an unbounded rotating mechanism, a {@link FlywheelActuator}. The steer
 * actuator is a {@link RotaryActuator} with no limits, which also owns the steer CANcoder's
 * monitoring. PID gains are not tuned here: they are {@link
 * frc.lib.actuators.Actuator.SharedTunablePid}s shared by all four modules and attached by {@link
 * ModuleFactory}.
 */
public class Module implements AutoCloseable {
    private final String name;
    private final SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants;

    private final FlywheelActuator<?> driveActuator;
    private final RotaryActuator<?, ?> steerActuator;

    private final ModuleOdometryIO odometryIO;
    private final ModuleOdometryIOInputsAutoLogged odometryInputs = new ModuleOdometryIOInputsAutoLogged();

    private final Alert driveDisconnectedAlert;
    private final Alert turnDisconnectedAlert;
    private final Alert turnEncoderDisconnectedAlert;
    private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

    /**
     * Constructs a new Module.
     *
     * @param name Name of the module, used for logging
     * @param constants Module-specific constants from the drivetrain constants
     * @param driveActuator the wheel drive motor, reporting wheel rotations
     * @param steerActuator the steering motor, reporting module rotations; if it has an absolute
     *     encoder, the module watches it for the disconnect alert
     * @param odometryIO source of high-frequency odometry samples
     */
    public Module(
            String name,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants,
            FlywheelActuator<?> driveActuator,
            RotaryActuator<?, ?> steerActuator,
            ModuleOdometryIO odometryIO) {
        this.name = name;
        this.constants = constants;
        this.driveActuator = driveActuator;
        this.steerActuator = steerActuator;
        this.odometryIO = odometryIO;

        driveDisconnectedAlert = new Alert(
                "drivetrain_drive_motor_" + name + "_disconnect",
                "Disconnected drive motor on module " + name + ".",
                Level.HIGH);
        turnDisconnectedAlert = new Alert(
                "drivetrain_azimuth_motor_" + name + "_disconnect",
                "Disconnected turn motor on module " + name + ".",
                Level.HIGH);
        turnEncoderDisconnectedAlert = new Alert(
                "drivetrain_encoder_" + name + "_disconnect",
                "Disconnected turn encoder on module " + name + ".",
                Level.HIGH);
    }

    /** Updates inputs, processes odometry data, and updates connection alerts. */
    public void periodic() {
        driveActuator.periodic();
        steerActuator.periodic();

        odometryIO.updateInputs(odometryInputs);
        Logger.processInputs("Drive/Module" + name + "/Odometry", odometryInputs);

        // Calculate positions for odometry
        int sampleCount = odometryInputs.timestamps.length; // All signals are sampled together
        odometryPositions = new SwerveModulePosition[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            double positionMeters = odometryInputs.drivePositionsRad[i] * constants.WheelRadius;
            odometryPositions[i] = new SwerveModulePosition(positionMeters, odometryInputs.turnPositions[i]);
        }

        // Update alerts
        driveDisconnectedAlert.set(!driveActuator.isConnected());
        turnDisconnectedAlert.set(!steerActuator.isConnected());
        turnEncoderDisconnectedAlert.set(
                steerActuator.hasAbsoluteEncoder() && !steerActuator.isAbsoluteEncoderConnected());
    }

    /**
     * Runs the module with the specified setpoint state and returns the optimized state.
     *
     * @param state Desired module state (speed and angle)
     * @return Optimized and cosine-scaled module state
     */
    public SwerveModuleVelocity runSetpoint(SwerveModuleVelocity state) {
        // Optimize velocity setpoint
        state = state.optimize(getAngle());
        state = state.cosineScale(getAngle());

        // Apply setpoints
        driveActuator.runVelocity(RadiansPerSecond.of(state.velocity / constants.WheelRadius), PIDSlot.SLOT_0);
        steerActuator.runUnprofiledPosition(Rotations.of(state.angle.getRotations()), PIDSlot.SLOT_0);
        return state;
    }

    /**
     * Runs the module with the specified output while controlling to zero degrees.
     *
     * @param output Drive motor torque current in amps (the drive uses torque-current control)
     */
    public void runCharacterization(double output) {
        driveActuator.runCurrent(Amps.of(output));
        steerActuator.runUnprofiledPosition(Rotations.zero(), PIDSlot.SLOT_0);
    }

    /** Disables all outputs to motors. */
    public void stop() {
        driveActuator.runVoltage(Volts.zero());
        steerActuator.runVoltage(Volts.zero());
    }

    /** Returns the current turn angle of the module. */
    public Rotation2d getAngle() {
        return new Rotation2d(steerActuator.getPosition().in(Radians));
    }

    /** Returns the current drive position of the module in meters. */
    public double getPositionMeters() {
        return driveActuator.getPosition().in(Radians) * constants.WheelRadius;
    }

    /** Returns the current drive velocity of the module in meters per second. */
    public double getVelocityMetersPerSec() {
        return driveActuator.getVelocity().in(RadiansPerSecond) * constants.WheelRadius;
    }

    /** Returns the module position (turn angle and drive position). */
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(getPositionMeters(), getAngle());
    }

    /** Returns the module state (turn angle and drive velocity). */
    public SwerveModuleVelocity getState() {
        return new SwerveModuleVelocity(getVelocityMetersPerSec(), getAngle());
    }

    /** Returns the module positions received this cycle. */
    public SwerveModulePosition[] getOdometryPositions() {
        return odometryPositions;
    }

    /** Returns the timestamps of the samples received this cycle, in seconds. */
    public double[] getOdometryTimestamps() {
        return odometryInputs.timestamps;
    }

    /** Returns the drive position in radians. */
    public double getWheelRadiusCharacterizationPosition() {
        return driveActuator.getPosition().in(Radians);
    }

    /** Returns the drive velocity in rotations/sec (Phoenix native units). */
    public double getFFCharacterizationVelocity() {
        return driveActuator.getVelocity().in(RotationsPerSecond);
    }

    /**
     * Registers the module's drive and turn motors to the power profiler.
     *
     * @param key The key to use for the module in the power profiler
     * @param powerProfiler The power profiler to register the module's motors to
     */
    public void registerModules(String key, PowerProfiler powerProfiler) {
        powerProfiler.registerMechanism(key + "/Drive", driveActuator);
        powerProfiler.registerMechanism(key + "/Turn", steerActuator);
    }

    /** Return the name of this module. */
    public String getName() {
        return name;
    }

    @Override
    public void close() {
        driveActuator.close();
        steerActuator.close();
    }
}
