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

package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import frc.lib.actuators.Actuator.SharedTunablePid;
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
import frc.lib.util.Device;
import frc.lib.util.PID;
import frc.robot.Constants;
import frc.robot.Ports;
import java.util.Optional;
import org.wpilib.math.system.DCMotor;

/**
 * Builds {@link Module}s for the current robot mode. All four modules share one set of drive gains
 * and one set of steer gains, so a single dashboard edit tunes every module.
 */
final class ModuleFactory {
    private static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60Foc(1);
    // Monitoring only: the steer motor reads the CANcoder itself, so this needn't be fast.
    private static final double STEER_ENCODER_MONITOR_HZ = 10.0;
    private static final DCMotor STEER_MOTOR = DCMotor.getKrakenX44Foc(1);

    private final SharedTunablePid drivePid = new SharedTunablePid(
            "Drive/PID/Drive", new PID(SlotConfigs.from(DriveConstants.FrontLeft.DriveMotorGains)));
    /**
     * Steer gains for the sim. The real gains are sized for a motor controller closing the loop at 1
     * kHz; the sim steps the mechanism once per robot loop, and the steer's tiny inertia makes those
     * gains chatter. These are deliberately soft.
     */
    private static final PID SIM_STEER_PID = new PID(30.0, 0.0, 8.0);

    private final SharedTunablePid steerPid = new SharedTunablePid(
            "Drive/PID/Steer",
            Constants.CURRENT_MODE == Constants.Mode.SIM
                    ? SIM_STEER_PID
                    : new PID(SlotConfigs.from(DriveConstants.FrontLeft.SteerMotorGains)));

    /**
     * Creates one module.
     *
     * @param name module name used for logging
     * @param constants the module's constants
     * @return the module
     */
    Module create(
            String name,
            SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration> constants) {
        if (constants.DriveMotorClosedLoopOutput != ClosedLoopOutputType.TorqueCurrentFOC
                || constants.SteerMotorClosedLoopOutput != ClosedLoopOutputType.TorqueCurrentFOC) {
            throw new IllegalStateException(
                    "Module actuators run torque-current FOC; Voltage closed-loop output is" + " not supported.");
        }

        String driveName = "Drive/Module" + name + "/Drive";
        String steerName = "Drive/Module" + name + "/Steer";
        Device.CAN driveId = new Device.CAN(constants.DriveMotorId, Ports.DRIVETRAIN_BUS.getName());
        Device.CAN steerId = new Device.CAN(constants.SteerMotorId, Ports.DRIVETRAIN_BUS.getName());

        FlywheelActuator<?> drive;
        RotaryActuator<?, ?> steer;
        ModuleOdometryIO odometry;

        switch (Constants.CURRENT_MODE) {
            case REAL -> {
                MotorIOTalonFX driveIO = new MotorIOTalonFX(driveName, DRIVE_MOTOR, driveConfig(constants), driveId);
                MotorIOTalonFX steerIO =
                        new MotorIOTalonFX(steerName, STEER_MOTOR, steerConfig(constants, true), steerId);
                driveIO.setEncoderPosition(Rotations.zero());

                drive = new FlywheelActuatorReal(driveName, driveIO);
                // The steer motor reads the CANcoder itself (fused feedback); the actuator only
                // monitors it. The IO also applies the magnet offset and direction.
                steer = new RotaryActuatorReal(
                        steerName,
                        steerIO,
                        Optional.empty(),
                        Optional.of(new AbsoluteEncoderIOCANCoder(
                                new Device.CAN(constants.EncoderId, Ports.DRIVETRAIN_BUS.getName()),
                                encoderConfig(constants),
                                1.0,
                                STEER_ENCODER_MONITOR_HZ)),
                        steerName + "/Encoder");
                odometry = new ModuleOdometryIOTalonFX(driveIO, steerIO);
            }
            case SIM -> {
                // The sim has no CANcoder, so the steer motor uses its internal sensor.
                MotorIOTalonFXSim driveIO = new MotorIOTalonFXSim(
                        driveName, MotorType.KrakenX60, DRIVE_MOTOR, driveConfig(constants), driveId);
                MotorIOTalonFXSim steerIO = new MotorIOTalonFXSim(
                        steerName, MotorType.KrakenX44, STEER_MOTOR, steerConfig(constants, false), steerId);

                drive = new FlywheelActuatorSim(
                        driveName,
                        driveIO,
                        DRIVE_MOTOR,
                        constants.DriveMotorGearRatio,
                        1,
                        KilogramSquareMeters.of(constants.DriveInertia),
                        RotationsPerSecond.of(1.0));
                steer = new RotaryActuatorSim(
                        steerName,
                        steerIO,
                        STEER_MOTOR,
                        constants.SteerMotorGearRatio,
                        1,
                        KilogramSquareMeters.of(constants.SteerInertia),
                        false,
                        Optional.empty(),
                        Optional.empty(),
                        "");
                odometry = new ModuleOdometryIOSim(drive::getPosition, steer::getPosition);
            }
            case REPLAY -> {
                drive = new FlywheelActuator<>(driveName, new MotorIO() {}) {};
                steer = new RotaryActuator<>(steerName, Optional.empty(), new MotorIO() {}, Optional.empty(), "") {};
                odometry = new ModuleOdometryIO() {};
            }
            default -> throw new IllegalStateException("Unrecognized Robot Mode");
        }

        drive.withRadius(Meters.of(constants.WheelRadius));
        drive.enableTunablePID(PIDSlot.SLOT_0, drivePid);
        steer.enableTunablePID(PIDSlot.SLOT_0, steerPid);

        return new Module(name, constants, drive, steer, odometry);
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

    private static TalonFXConfiguration steerConfig(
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
            config.Slot0 = Slot0Configs.from(SIM_STEER_PID.toSlotConfigs());
            config.Feedback.RotorToSensorRatio = 1.0;
            config.Feedback.SensorToMechanismRatio = constants.SteerMotorGearRatio;
            config.TorqueCurrent.PeakForwardTorqueCurrent =
                    DriveConstants.getTurnCurrentMax().in(org.wpilib.units.Units.Amps);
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
        CANcoderConfiguration config = constants.EncoderInitialConfigs;
        config.MagnetSensor.MagnetOffset = constants.EncoderOffset;
        config.MagnetSensor.SensorDirection = constants.EncoderInverted
                ? SensorDirectionValue.Clockwise_Positive
                : SensorDirectionValue.CounterClockwise_Positive;
        return config;
    }
}
