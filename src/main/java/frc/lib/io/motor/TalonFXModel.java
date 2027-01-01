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

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicTorqueCurrentFOC;
import com.ctre.phoenix6.controls.MotionMagicVelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.controls.params.FDCurrentLimitsParams;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.trajectory.TrapezoidProfile;

/**
 * Calculates what a Talon FX does, for the physics simulation.
 *
 * <p>Phoenix comes with simulated Talon FXs, but they run on their own threads at the speed of the wall
 * clock. That makes results depend on how busy the computer is, and means that a 20 s auto always takes
 * 20 s. This one only does something when it is asked to, so the simulation can run as fast as the
 * computer can, and gives the same result every time. {@code TalonFXModelTest} checks that both do the
 * same.
 *
 * <p>Covers the control requests that {@link MotorIOTalonFX} uses. Positions and velocities are those of
 * the mechanism in rotations, as in robot code.
 */
final class TalonFXModel {
    // A shorted motor's magnetic field limits its current. At 1 to 2.5 m/s, the drive motors of the 2026
    // robot braked as hard as this current would, so the wheels skidded (LOGS)
    private static final double MAX_BRAKE_AMPS = 95.0;

    /**
     * What the motor controller did, and what it says about its control loop.
     *
     * @param torqueAmps current that makes torque, in the mechanism's direction
     * @param volts voltage given to the motor
     * @param supplyAmps current from the battery
     * @param reference where a closed loop wants to be right now, in rotations or rotations per second
     * @param referenceSlope how fast the reference moves
     * @param error how far the mechanism is from the reference
     */
    record Output(
            double torqueAmps, double volts, double supplyAmps, double reference, double referenceSlope, double error) {
        static final Output NOTHING = new Output(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

        Output withLoop(double reference, double referenceSlope, double error) {
            return new Output(torqueAmps, volts, supplyAmps, reference, referenceSlope, error);
        }
    }

    private final DCMotor motor;
    private final TalonFXConfiguration config;
    private final FDCurrentLimitsParams dynamicLimits;
    private final double rotorToMechanismRatio;

    private Class<?> previousRequest = null;
    private double integral = 0.0;
    // Where Motion Magic's profile is
    private double profilePosition = 0.0;
    private double profileVelocity = 0.0;

    /**
     * Creates a motor controller.
     *
     * @param motor one bare motor
     * @param config its configuration. Later changes to it have an effect too
     * @param dynamicLimits current limits that are sent with every request. While they are on, they replace the
     *     supply current limit in the configuration. Later changes have an effect too
     * @param rotorToMechanismRatio how many times the motor turns per rotation of the mechanism
     */
    TalonFXModel(
            DCMotor motor,
            TalonFXConfiguration config,
            FDCurrentLimitsParams dynamicLimits,
            double rotorToMechanismRatio) {
        this.motor = motor;
        this.config = config;
        this.dynamicLimits = dynamicLimits;
        this.rotorToMechanismRatio = rotorToMechanismRatio;
    }

    /**
     * Runs the control loop once.
     *
     * @param request what robot code asked for
     * @param position of the mechanism, in rotations
     * @param velocity of the mechanism, in rotations per second
     * @param batteryVolts voltage of the battery
     * @param enabled whether the robot is enabled
     * @param seconds time since the last call
     */
    Output update(
            ControlRequest request,
            double position,
            double velocity,
            double batteryVolts,
            boolean enabled,
            double seconds) {
        // The voltage that the turning motor makes by itself
        double ownVolts = velocity * rotorToMechanismRatio * 2.0 * Math.PI / motor.Kv;
        if (request.getClass() != previousRequest || !enabled) {
            integral = 0.0;
            profilePosition = position;
            profileVelocity = velocity;
        }
        previousRequest = request.getClass();
        if (!enabled) {
            return neutral(ownVolts);
        }

        return switch (request) {
            case StaticBrake brake -> brake(ownVolts);
            case VoltageOut out -> runVolts(out.Output, out.IgnoreSoftwareLimits, position, ownVolts, batteryVolts);
            case DutyCycleOut out ->
                runVolts(out.Output * batteryVolts, out.IgnoreSoftwareLimits, position, ownVolts, batteryVolts);
            case TorqueCurrentFOC out ->
                runAmps(
                        out.Output,
                        out.MaxAbsDutyCycle * batteryVolts,
                        out.IgnoreSoftwareLimits,
                        position,
                        ownVolts,
                        batteryVolts);
            case PositionTorqueCurrentFOC to -> {
                double error = shortestWay(to.Position - position);
                double amps = to.FeedForward
                        + controlPosition(slot(to.Slot), error, to.Velocity, 0.0, position, velocity, seconds);
                yield runAmps(amps, batteryVolts, to.IgnoreSoftwareLimits, position, ownVolts, batteryVolts)
                        .withLoop(to.Position, to.Velocity, error);
            }
            case MotionMagicTorqueCurrentFOC to -> {
                double velocityBefore = profileVelocity;
                moveProfileTo(position + shortestWay(to.Position - position), seconds);
                double error = profilePosition - position;
                double acceleration = (profileVelocity - velocityBefore) / seconds;
                double amps = to.FeedForward
                        + controlPosition(
                                slot(to.Slot), error, profileVelocity, acceleration, position, velocity, seconds);
                yield runAmps(amps, batteryVolts, to.IgnoreSoftwareLimits, position, ownVolts, batteryVolts)
                        .withLoop(profilePosition, profileVelocity, error);
            }
            case VelocityTorqueCurrentFOC to -> {
                double error = to.Velocity - velocity;
                double amps = to.FeedForward
                        + controlVelocity(slot(to.Slot), error, to.Velocity, to.Acceleration, position, seconds);
                yield runAmps(amps, batteryVolts, to.IgnoreSoftwareLimits, position, ownVolts, batteryVolts)
                        .withLoop(to.Velocity, to.Acceleration, error);
            }
            case MotionMagicVelocityTorqueCurrentFOC to -> {
                double limit = to.Acceleration != 0.0 ? to.Acceleration : config.MotionMagic.MotionMagicAcceleration;
                double change = Math.clamp(to.Velocity - profileVelocity, -limit * seconds, limit * seconds);
                profileVelocity += change;
                double error = profileVelocity - velocity;
                double amps = to.FeedForward
                        + controlVelocity(slot(to.Slot), error, profileVelocity, change / seconds, position, seconds);
                yield runAmps(amps, batteryVolts, to.IgnoreSoftwareLimits, position, ownVolts, batteryVolts)
                        .withLoop(profileVelocity, change / seconds, error);
            }
            // CoastOut, or something that MotorIOTalonFX doesn't use
            default -> new Output(0.0, ownVolts, 0.0, 0.0, 0.0, 0.0);
        };
    }

    private double controlPosition(
            SlotConfigs gains,
            double error,
            double wantedVelocity,
            double wantedAcceleration,
            double position,
            double velocity,
            double seconds) {
        integral += error * seconds;
        double direction = gains.StaticFeedforwardSign == StaticFeedforwardSignValue.UseClosedLoopSign
                ? Math.signum(error)
                : Math.signum(wantedVelocity);
        return gains.kP * error
                + gains.kI * integral
                + gains.kD * (wantedVelocity - velocity)
                + gains.kS * direction
                + gains.kV * wantedVelocity
                + gains.kA * wantedAcceleration
                + gravity(gains, position);
    }

    // Leaves out kD, which would need the acceleration, and which nobody uses for velocity
    private double controlVelocity(
            SlotConfigs gains,
            double error,
            double wantedVelocity,
            double wantedAcceleration,
            double position,
            double seconds) {
        integral += error * seconds;
        return gains.kP * error
                + gains.kI * integral
                + gains.kS * Math.signum(wantedVelocity)
                + gains.kV * wantedVelocity
                + gains.kA * wantedAcceleration
                + gravity(gains, position);
    }

    private static double gravity(SlotConfigs gains, double position) {
        return gains.GravityType == GravityTypeValue.Arm_Cosine
                ? gains.kG * Math.cos(position * 2.0 * Math.PI)
                : gains.kG;
    }

    private void moveProfileTo(double goal, double seconds) {
        var limits = new TrapezoidProfile.Constraints(
                config.MotionMagic.MotionMagicCruiseVelocity, config.MotionMagic.MotionMagicAcceleration);
        if (limits.maxVelocity <= 0.0 || limits.maxAcceleration <= 0.0) {
            return; // Not configured, so it doesn't move
        }
        var next = TrapezoidProfile.generate(
                        limits,
                        new TrapezoidProfile.State(profilePosition, profileVelocity),
                        new TrapezoidProfile.State(goal, 0.0))
                .sampleAt(seconds);
        profilePosition = next.position;
        profileVelocity = next.velocity;
    }

    /** With continuous wrap, as for steering, it never turns more than half a rotation. */
    private double shortestWay(double error) {
        return config.ClosedLoopGeneral.ContinuousWrap ? Math.IEEEremainder(error, 1.0) : error;
    }

    private SlotConfigs slot(int number) {
        return switch (number) {
            case 1 -> SlotConfigs.from(config.Slot1);
            case 2 -> SlotConfigs.from(config.Slot2);
            default -> SlotConfigs.from(config.Slot0);
        };
    }

    private Output runVolts(
            double volts, boolean ignoreSoftLimits, double position, double ownVolts, double batteryVolts) {
        double wanted = Math.clamp(volts, config.Voltage.PeakReverseVoltage, config.Voltage.PeakForwardVoltage);
        if (!ignoreSoftLimits && isPastSoftLimit(position, wanted)) {
            return neutral(ownVolts);
        }
        double most = statorLimit();
        double amps = Math.clamp((wanted - ownVolts) / motor.R, -most, most);
        return limitToBattery(amps, batteryVolts, ownVolts, batteryVolts);
    }

    private Output runAmps(
            double amps,
            double maxVolts,
            boolean ignoreSoftLimits,
            double position,
            double ownVolts,
            double batteryVolts) {
        if (!ignoreSoftLimits && isPastSoftLimit(position, amps)) {
            return neutral(ownVolts);
        }
        double most = statorLimit();
        double limited = Math.clamp(
                amps,
                Math.max(-most, config.TorqueCurrent.PeakReverseTorqueCurrent),
                Math.min(most, config.TorqueCurrent.PeakForwardTorqueCurrent));
        return limitToBattery(limited, maxVolts, ownVolts, batteryVolts);
    }

    private double statorLimit() {
        CurrentLimitsConfigs limits = config.CurrentLimits;
        return limits.StatorCurrentLimitEnable ? limits.StatorCurrentLimit : Double.POSITIVE_INFINITY;
    }

    private boolean isPastSoftLimit(double position, double output) {
        var limits = config.SoftwareLimitSwitch;
        return (output > 0.0 && limits.ForwardSoftLimitEnable && position > limits.ForwardSoftLimitThreshold)
                || (output < 0.0 && limits.ReverseSoftLimitEnable && position < limits.ReverseSoftLimitThreshold);
    }

    /** Limits the current to what the voltage and the supply current limit allow. */
    private Output limitToBattery(double wantedAmps, double maxVolts, double ownVolts, double batteryVolts) {
        double amps = Math.clamp(
                wantedAmps,
                Math.min(0.0, (-maxVolts - ownVolts) / motor.R),
                Math.max(0.0, (maxVolts - ownVolts) / motor.R));
        boolean dynamic = dynamicLimits.EnableDynamicSupplyCurrentLimit;
        boolean limited =
                dynamic ? dynamicLimits.SupplyCurrentLimitEnable : config.CurrentLimits.SupplyCurrentLimitEnable;
        double limit = dynamic ? dynamicLimits.SupplyCurrentLimit : config.CurrentLimits.SupplyCurrentLimit;
        double power = (amps * motor.R + ownVolts) * amps;
        double maxPower = limit * batteryVolts;
        if (limited && power > maxPower) {
            // Solves (amps R + ownVolts) amps = maxPower
            double along = ownVolts * Math.signum(amps);
            amps = Math.signum(amps) * (Math.sqrt(along * along + 4.0 * motor.R * maxPower) - along) / (2.0 * motor.R);
        }
        double volts = amps * motor.R + ownVolts;
        double supplyAmps = batteryVolts < 1.0 ? 0.0 : volts * amps / batteryVolts;
        return new Output(amps, volts, supplyAmps, 0.0, 0.0, 0.0);
    }

    private Output neutral(double ownVolts) {
        return config.MotorOutput.NeutralMode == NeutralModeValue.Brake
                ? brake(ownVolts)
                : new Output(0.0, ownVolts, 0.0, 0.0, 0.0, 0.0);
    }

    /** Brake mode connects the motor's wires to each other, so its own voltage drives a current. */
    private Output brake(double ownVolts) {
        double amps = -Math.clamp(ownVolts / motor.R, -MAX_BRAKE_AMPS, MAX_BRAKE_AMPS);
        return new Output(amps, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
}
