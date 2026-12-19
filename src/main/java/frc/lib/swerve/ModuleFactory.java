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
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import frc.lib.actuators.Actuator.SharedTunablePid;
import frc.lib.actuators.SimFriction;
import frc.lib.actuators.flywheel.FlywheelActuator;
import frc.lib.actuators.flywheel.FlywheelActuatorReal;
import frc.lib.actuators.flywheel.FlywheelActuatorSim;
import frc.lib.actuators.rotary.RotaryActuator;
import frc.lib.actuators.rotary.RotaryActuatorReal;
import frc.lib.actuators.rotary.RotaryActuatorSim;
import frc.lib.io.absoluteencoder.AbsoluteEncoderIOCANCoder;
import frc.lib.io.motor.MotorIO;
import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.io.motor.MotorIOTalonFX;
import frc.lib.io.motor.MotorIOTalonFXSim;
import frc.lib.io.odometry.ModuleOdometryIO;
import frc.lib.io.odometry.ModuleOdometryIOSim;
import frc.lib.io.odometry.ModuleOdometryIOTalonFX;
import frc.lib.util.Device;
import frc.lib.util.PID;
import java.util.Optional;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.MomentOfInertia;

/**
 * Builds {@link Module}s. One factory is used for all four modules of a drivetrain, so they share
 * one set of drive gains and one set of steer gains: a single dashboard edit tunes every module.
 *
 * <p>The factory is told everything it needs to know and reads nothing from the robot project. The
 * caller picks which of {@link #real}, {@link #sim} and {@link #replay} to call, as the other
 * subsystems' constants classes do.
 */
public final class ModuleFactory {
    // Monitoring only: the steer motor reads the CANcoder itself, so this needn't be fast.
    private static final double STEER_ENCODER_MONITOR_HZ = 10.0;

    private static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60Foc(1);
    private static final DCMotor STEER_MOTOR = DCMotor.getKrakenX44Foc(1);

    private final String canBus;
    private final PID steerGains;
    private final Current simSteerCurrentLimit;
    private final MomentOfInertia simDriveInertia;
    private final SimFriction simDriveFriction;
    private final SimFriction simSteerFriction;
    private final SharedTunablePid drivePid;
    private final SharedTunablePid steerPid;

    /**
     * Creates a factory.
     *
     * @param canBus name of the CAN bus the modules' devices are on
     * @param driveGains the default drive velocity gains, shared by all modules
     * @param steerGains the default steer position gains, shared by all modules. In the sim these
     *     are also written to the steer motor's configuration. They should be softer than the
     *     real gains: the real ones are sized for a motor controller closing the loop at 1 kHz,
     *     while the sim steps the mechanism once per robot loop, and a swerve steer's tiny inertia
     *     makes stiff gains chatter.
     * @param simSteerCurrentLimit the simulated steer motors' torque-current limit
     * @param simDriveInertia the inertia the simulated drive motors see at the wheel shaft. Used in
     *     place of the module constants' DriveInertia, which the Tuner generates as a placeholder,
     * @param simDriveFriction the simulated friction of the wheel on the drive motor
     * @param simSteerFriction the simulated friction of the wheel on the steer motor
     */
    public ModuleFactory(
            String canBus,
            PID driveGains,
            PID steerGains,
            Current simSteerCurrentLimit,
            MomentOfInertia simDriveInertia,
            SimFriction simDriveFriction,
            SimFriction simSteerFriction) {
        this.canBus = canBus;
        this.steerGains = steerGains;
        this.simSteerCurrentLimit = simSteerCurrentLimit;
        this.simDriveInertia = simDriveInertia;
        this.simDriveFriction = simDriveFriction;
        this.simSteerFriction = simSteerFriction;

        this.drivePid = new SharedTunablePid("Drive/PID/Drive", driveGains);
        this.steerPid = new SharedTunablePid("Drive/PID/Steer", steerGains);
    }

    /**
     * Creates a module backed by real hardware.
     *
     * @param name module name used for logging
     * @param constants the module's constants
     * @param odometryThread the thread that samples the module's positions at high frequency
     * @return the module
     */
    public Module real(
            String name,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants,
            PhoenixOdometryThread odometryThread) {
        requireTorqueCurrentOutput(constants);
        String driveName = driveName(name);
        String steerName = steerName(name);

        MotorIOTalonFX driveIO = new MotorIOTalonFX(
                driveName, DRIVE_MOTOR, driveConfig(constants), new Device.CAN(constants.DriveMotorId, canBus));
        MotorIOTalonFX steerIO = new MotorIOTalonFX(
                steerName, STEER_MOTOR, steerConfig(constants, true), new Device.CAN(constants.SteerMotorId, canBus));
        driveIO.setEncoderPosition(Rotations.zero());

        FlywheelActuator<?> drive = new FlywheelActuatorReal(driveName, driveIO);
        // The steer motor reads the CANcoder itself (fused feedback); the actuator only monitors it.
        // The IO also applies the magnet offset and direction.
        RotaryActuator<?, ?> steer = new RotaryActuatorReal(
                steerName,
                steerIO,
                Optional.empty(),
                Optional.of(new AbsoluteEncoderIOCANCoder(
                        new Device.CAN(constants.EncoderId, canBus),
                        encoderConfig(constants),
                        1.0,
                        STEER_ENCODER_MONITOR_HZ)),
                steerName + "/Encoder");

        return build(name, constants, drive, steer, new ModuleOdometryIOTalonFX(odometryThread, driveIO, steerIO));
    }

    /**
     * Creates a simulated module. The sim has no CANcoder, so the steer motor uses its internal
     * sensor.
     *
     * @param name module name used for logging
     * @param constants the module's constants
     * @return the module
     */
    public Module sim(
            String name,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants) {
        requireTorqueCurrentOutput(constants);
        String driveName = driveName(name);
        String steerName = steerName(name);

        MotorIOTalonFXSim driveIO = new MotorIOTalonFXSim(
                driveName,
                MotorType.KrakenX60,
                DRIVE_MOTOR,
                driveConfig(constants),
                new Device.CAN(constants.DriveMotorId, canBus));
        MotorIOTalonFXSim steerIO = new MotorIOTalonFXSim(
                steerName,
                MotorType.KrakenX44,
                STEER_MOTOR,
                steerConfig(constants, false),
                new Device.CAN(constants.SteerMotorId, canBus));

        FlywheelActuator<?> drive = new FlywheelActuatorSim(
                driveName,
                driveIO,
                DRIVE_MOTOR,
                constants.DriveMotorGearRatio,
                1,
                simDriveInertia,
                RotationsPerSecond.of(1.0),
                simDriveFriction);
        RotaryActuator<?, ?> steer = new RotaryActuatorSim(
                steerName,
                steerIO,
                STEER_MOTOR,
                constants.SteerMotorGearRatio,
                1,
                KilogramSquareMeters.of(constants.SteerInertia),
                false,
                Optional.empty(),
                Optional.empty(),
                "",
                simSteerFriction);

        return build(name, constants, drive, steer, new ModuleOdometryIOSim(drive::getPosition, steer::getPosition));
    }

    /**
     * Creates a module with no hardware, for log replay.
     *
     * @param name module name used for logging
     * @param constants the module's constants
     * @return the module
     */
    public Module replay(
            String name,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants) {
        FlywheelActuator<?> drive = new FlywheelActuator<>(driveName(name), new MotorIO() {}) {};
        RotaryActuator<?, ?> steer =
                new RotaryActuator<>(steerName(name), Optional.empty(), new MotorIO() {}, Optional.empty(), "") {};
        return build(name, constants, drive, steer, new ModuleOdometryIO() {});
    }

    private Module build(
            String name,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants,
            FlywheelActuator<?> drive,
            RotaryActuator<?, ?> steer,
            ModuleOdometryIO odometry) {
        drive.withRadius(Meters.of(constants.WheelRadius));
        drive.enableTunablePID(PIDSlot.SLOT_0, drivePid);
        steer.enableTunablePID(PIDSlot.SLOT_0, steerPid);
        return new Module(name, constants, drive, steer, odometry);
    }

    private static String driveName(String moduleName) {
        return "Drive/Module" + moduleName + "/Drive";
    }

    private static String steerName(String moduleName) {
        return "Drive/Module" + moduleName + "/Steer";
    }

    private static void requireTorqueCurrentOutput(
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants) {
        if (constants.DriveMotorClosedLoopOutput != ClosedLoopOutputType.TorqueCurrentFOC
                || constants.SteerMotorClosedLoopOutput != ClosedLoopOutputType.TorqueCurrentFOC) {
            throw new IllegalStateException(
                    "Module actuators run torque-current FOC; Voltage closed-loop output is not supported.");
        }
    }

    private static TalonFXConfiguration driveConfig(
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants) {
        var config = constants.DriveMotorInitialConfigs.clone();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.Slot0 = constants.DriveMotorGains;
        config.Feedback.SensorToMechanismRatio = constants.DriveMotorGearRatio;
        config.TorqueCurrent.PeakForwardTorqueCurrent = constants.SlipCurrent;
        config.TorqueCurrent.PeakReverseTorqueCurrent = -constants.SlipCurrent;
        config.MotorOutput.Inverted = constants.DriveMotorInverted
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;
        return config;
    }

    private TalonFXConfiguration steerConfig(
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants,
            boolean useCancoder) {
        // Starts from an empty config, as the previous ModuleIOTalonFX did, so
        // constants.SteerMotorInitialConfigs (and its stator limit) is still not applied.
        var config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.Slot0 = constants.SteerMotorGains;
        if (useCancoder) {
            config.Feedback.FeedbackRemoteSensorID = constants.EncoderId;
            config.Feedback.FeedbackSensorSource = switch (constants.FeedbackSource) {
                case RemoteCANcoder -> FeedbackSensorSourceValue.RemoteCANcoder;
                case FusedCANcoder -> FeedbackSensorSourceValue.FusedCANcoder;
                case SyncCANcoder -> FeedbackSensorSourceValue.SyncCANcoder;
                default ->
                    throw new RuntimeException("Unsupported swerve steer feedback source: " + constants.FeedbackSource);
            };
            config.Feedback.RotorToSensorRatio = constants.SteerMotorGearRatio;
        } else {
            config.Slot0 = Slot0Configs.from(steerGains.toSlotConfigs());
            config.Feedback.RotorToSensorRatio = 1.0;
            config.Feedback.SensorToMechanismRatio = constants.SteerMotorGearRatio;
            config.TorqueCurrent.PeakForwardTorqueCurrent = simSteerCurrentLimit.in(Amps);
            config.TorqueCurrent.PeakReverseTorqueCurrent = -config.TorqueCurrent.PeakForwardTorqueCurrent;
        }
        config.MotionMagic.MotionMagicCruiseVelocity = 100.0 / constants.SteerMotorGearRatio;
        config.MotionMagic.MotionMagicAcceleration = config.MotionMagic.MotionMagicCruiseVelocity / 0.100;
        config.MotionMagic.MotionMagicExpo_kV = 0.12 * constants.SteerMotorGearRatio;
        config.MotionMagic.MotionMagicExpo_kA = 0.1;
        config.ClosedLoopGeneral.ContinuousWrap = true;
        config.MotorOutput.Inverted = constants.SteerMotorInverted
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;
        return config;
    }

    private static CANcoderConfiguration encoderConfig(
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants) {
        CANcoderConfiguration config = constants.EncoderInitialConfigs.clone();
        config.MagnetSensor.MagnetOffset = constants.EncoderOffset;
        config.MagnetSensor.SensorDirection = constants.EncoderInverted
                ? SensorDirectionValue.Clockwise_Positive
                : SensorDirectionValue.CounterClockwise_Positive;
        return config;
    }
}
