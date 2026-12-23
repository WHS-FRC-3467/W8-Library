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
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import frc.lib.util.CANUpdateThread;
import frc.lib.util.Device;
import frc.lib.util.PID;
import java.util.Optional;
import java.util.OptionalDouble;
import lombok.AccessLevel;
import lombok.Getter;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * Abstraction for a CTRE TalonFX motor implementing the {@link MotorIO} interface. Wraps motor
 * setup, control modes, telemetry polling, and error handling.
 */
public class MotorIOTalonFX implements MotorIO {
    private static final java.util.logging.Logger LOGGER =
            java.util.logging.Logger.getLogger(MotorIOTalonFX.class.getName());

    public record TalonFXFollower(Device.CAN id, boolean opposesMain) {}

    protected final TalonFX motor;
    protected final TalonFX[] followers;

    // Cached signals for performance and easier access
    protected final StatusSignal<Angle> position;
    protected final StatusSignal<AngularVelocity> velocity;
    protected final StatusSignal<Voltage> supplyVoltage;
    protected final StatusSignal<Voltage> appliedVoltage;
    protected final StatusSignal<Current> supplyCurrent;
    protected final StatusSignal<Current> torqueCurrent;
    protected final StatusSignal<Temperature> temperature;
    protected final StatusSignal<Double> closedLoopError;
    protected final StatusSignal<Double> closedLoopReference;
    protected final StatusSignal<Double> closedLoopReferenceSlope;

    // Preconfigured control objects reused for efficiency
    protected final CoastOut coastControl = new CoastOut();
    protected final StaticBrake brakeControl = new StaticBrake();
    protected final VoltageOut voltageControl = new VoltageOut(0).withEnableFOC(true);
    protected final TorqueCurrentFOC currentControl = new TorqueCurrentFOC(0);
    protected final DutyCycleOut dutyCycleControl = new DutyCycleOut(0).withEnableFOC(true);
    protected final MotionMagicTorqueCurrentFOC positionControl = new MotionMagicTorqueCurrentFOC(0);
    protected final PositionTorqueCurrentFOC unprofiledPositionControl = new PositionTorqueCurrentFOC(0);
    protected final VelocityTorqueCurrentFOC velocityControl = new VelocityTorqueCurrentFOC(0);
    protected final MotionMagicVelocityTorqueCurrentFOC mmVelocityControl = new MotionMagicVelocityTorqueCurrentFOC(0);

    private final CANUpdateThread updateThread = new CANUpdateThread();
    private final Alert[] followerOnWrongBusAlert;
    private final Alert[] disconnectAlerts;
    private final Debouncer[] disconnectDebouncers;

    private volatile TalonFXConfiguration currentConfig;
    protected volatile Angle goalPosition = Rotations.of(0.0);
    protected volatile AngularVelocity goalVelocity = RotationsPerSecond.zero();

    // Motor parameters for use in PowerProfiler, sim, and other calculations
    @Getter(AccessLevel.PROTECTED)
    private int numberOfMotors;

    @Getter(AccessLevel.PROTECTED)
    private double rotorToSensorRatio;

    @Getter(AccessLevel.PROTECTED)
    private double sensorToMechanismRatio;

    @Getter(AccessLevel.PROTECTED)
    private double rotorToMechanismRatio;

    @Getter(AccessLevel.PROTECTED)
    private OptionalDouble motorTorqueConstant;

    // Caches for last-applied Motion Magic parameters (NaN = never applied)
    private double lastAppliedMmCruiseVelocity = Double.NaN;
    private double lastAppliedMmAcceleration = Double.NaN;
    private double lastRequestedMmCruiseVelocity = Double.NaN;
    private double lastRequestedMmAcceleration = Double.NaN;

    /**
     * Constructs and initializes a real TalonFX motor without a motor model, thereby disabling
     * certain diagnostics afforded by {@link frc.lib.util.PowerProfiler}.
     *
     * @param name The name of the motor(s)
     * @param config Configuration to apply to the motor(s), including the rotor-to-mechanism ratio
     * @param main CAN ID of the main motor
     * @param followerData Configuration data for the follower(s), with numMotors = followerLength +
     *     1
     */
    public MotorIOTalonFX(String name, TalonFXConfiguration config, Device.CAN main, TalonFXFollower... followerData) {
        this(name, Optional.empty(), config, main, followerData);
    }

    /**
     * Constructs and initializes a real TalonFX motor with a motor model, thereby enabling certain
     * diagnostics afforded by {@link frc.lib.util.PowerProfiler}.
     *
     * @param name The name of the motor(s)
     * @param motorModel The bare (i.e. ungeared) qty 1 {@link DCMotor} object containing the
     *     actuator's performance characteristics, often constructed through DCMotor.getX(1). For
     *     example, DCMotor.getKrakenX60Foc(1).
     * @param config Configuration to apply to the motor(s), including the rotor-to-mechanism ratio
     * @param main CAN ID of the main motor
     * @param followerData Configuration data for the follower(s), with numMotors = followerLength +
     *     1
     */
    public MotorIOTalonFX(
            String name,
            DCMotor motorModel,
            TalonFXConfiguration config,
            Device.CAN main,
            TalonFXFollower... followerData) {
        this(name, Optional.of(motorModel), config, main, followerData);
    }

    private MotorIOTalonFX(
            String name,
            Optional<DCMotor> motorModel,
            TalonFXConfiguration config,
            Device.CAN main,
            TalonFXFollower... followerData) {
        currentConfig = config;
        lastAppliedMmCruiseVelocity = config.MotionMagic.MotionMagicCruiseVelocity;
        lastAppliedMmAcceleration = config.MotionMagic.MotionMagicAcceleration;
        lastRequestedMmCruiseVelocity = lastAppliedMmCruiseVelocity;
        lastRequestedMmAcceleration = lastAppliedMmAcceleration;

        motor = new TalonFX(main.id(), new CANBus(main.bus()));
        updateThread
                .ctreCheckErrorAndRetry(() -> motor.getConfigurator().apply(config))
                .exceptionally(ex -> {
                    LOGGER.log(java.util.logging.Level.SEVERE, ex.toString(), ex);
                    return null;
                });

        // Initialize lists
        disconnectAlerts = new Alert[followerData.length + 1];
        disconnectAlerts[0] = new Alert("motor_" + name + "_disconnect", name + " is disconnected!", Level.HIGH);

        disconnectDebouncers = new Debouncer[followerData.length + 1];
        disconnectDebouncers[0] = new Debouncer(0.5);

        followerOnWrongBusAlert = new Alert[followerData.length];
        followers = new TalonFX[followerData.length];

        for (int i = 0; i < followerData.length; i++) {
            disconnectAlerts[i + 1] = new Alert(
                    "motor_" + name + "_follower_" + i + "_disconnect",
                    name + " follower " + i + " is disconnected!",
                    Level.HIGH);
            disconnectDebouncers[i + 1] = new Debouncer(0.5);

            Device.CAN id = followerData[i].id();

            if (!id.bus().equals(main.bus())) {
                followerOnWrongBusAlert[i] = new Alert(
                        "motor_" + name + "_follower_" + i + "_wrong_bus",
                        name + " follower " + i + " is on a different CAN bus than main!",
                        Level.HIGH);
                followerOnWrongBusAlert[i].set(true);
            }

            followers[i] = new TalonFX(id.id(), new CANBus(id.bus()));

            TalonFX follower = followers[i];
            updateThread
                    .ctreCheckErrorAndRetry(() -> follower.getConfigurator().apply(config))
                    .exceptionally(ex -> {
                        LOGGER.log(java.util.logging.Level.SEVERE, ex.toString(), ex);
                        return null;
                    });
            follower.setControl(new Follower(
                    main.id(),
                    followerData[i].opposesMain() ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));
        }

        // Use the bare, unreduced motor Kt. Motor count and gearing are applied separately
        // by the profiler using getNumberOfMotors() and getRotorToMechanismRatio()
        setMotorParameters(
                followers.length + 1,
                config.Feedback.RotorToSensorRatio,
                config.Feedback.SensorToMechanismRatio,
                motorModel.isPresent() ? OptionalDouble.of(motorModel.get().Kt) : OptionalDouble.empty());

        position = motor.getPosition(false);
        velocity = motor.getVelocity(false);
        supplyVoltage = motor.getSupplyVoltage(false);
        appliedVoltage = motor.getMotorVoltage(false);
        supplyCurrent = motor.getSupplyCurrent(false);
        torqueCurrent = motor.getTorqueCurrent(false);
        temperature = motor.getDeviceTemp(false);
        closedLoopError = motor.getClosedLoopError(false);
        closedLoopReference = motor.getClosedLoopReference(false);
        closedLoopReferenceSlope = motor.getClosedLoopReferenceSlope(false);

        updateThread
                .ctreCheckErrorAndRetry(() -> BaseStatusSignal.setUpdateFrequencyForAll(
                        100.0,
                        position,
                        velocity,
                        supplyVoltage,
                        appliedVoltage,
                        supplyCurrent,
                        torqueCurrent,
                        temperature,
                        closedLoopError,
                        closedLoopReference,
                        closedLoopReferenceSlope))
                .exceptionally(ex -> {
                    LOGGER.log(java.util.logging.Level.SEVERE, ex.toString(), ex);
                    return null;
                });

        // Queued after the update frequencies above so the signals it keeps are already set
        updateThread
                .ctreCheckErrorAndRetry(() -> motor.optimizeBusUtilization(0, 1.0))
                .exceptionally(ex -> {
                    LOGGER.log(java.util.logging.Level.SEVERE, ex.toString(), ex);
                    return null;
                });
    }

    /**
     * Returns the main motor's position signal (in mechanism units) so that a high-frequency
     * odometry thread can sample it. The caller owns that signal: do not refresh it from the robot
     * loop.
     *
     * @return the position status signal
     */
    public StatusSignal<Angle> getOdometryPositionSignal() {
        return motor.getPosition();
    }

    /**
     * Raises (or lowers) the CAN update frequency of the position signal. Queued behind the
     * constructor's own frequency configuration so that this call is the one that sticks.
     *
     * @param frequencyHz the new update frequency
     */
    public void setPositionUpdateFrequency(double frequencyHz) {
        updateThread
                .ctreCheckErrorAndRetry(() -> motor.getPosition().setUpdateFrequency(frequencyHz))
                .exceptionally(ex -> {
                    LOGGER.log(java.util.logging.Level.SEVERE, ex.toString(), ex);
                    return null;
                });
    }

    /**
     * Checks if the motor is currently running a position control mode.
     *
     * @return True if the motor is using a position control mode.
     */
    protected boolean isRunningPositionControl() {
        var control = motor.getAppliedControl();
        return (control instanceof PositionTorqueCurrentFOC)
                || (control instanceof PositionVoltage)
                || (control instanceof MotionMagicTorqueCurrentFOC)
                || (control instanceof DynamicMotionMagicTorqueCurrentFOC)
                || (control instanceof MotionMagicVoltage);
    }

    /**
     * Checks if the motor is currently running a velocity control mode.
     *
     * @return True if the motor is using a velocity control mode.
     */
    protected boolean isRunningVelocityControl() {
        var control = motor.getAppliedControl();
        return (control instanceof VelocityTorqueCurrentFOC)
                || (control instanceof VelocityVoltage)
                || (control instanceof MotionMagicVelocityTorqueCurrentFOC)
                || (control instanceof MotionMagicVelocityVoltage);
    }

    /**
     * Checks if the motor is running any Motion Magic mode.
     *
     * @return True if the motor is using a Motion Magic mode.
     */
    protected boolean isRunningMotionMagic() {
        var control = motor.getAppliedControl();
        return (control instanceof MotionMagicTorqueCurrentFOC)
                || (control instanceof DynamicMotionMagicTorqueCurrentFOC)
                || (control instanceof MotionMagicVelocityTorqueCurrentFOC)
                || (control instanceof MotionMagicVoltage)
                || (control instanceof MotionMagicVelocityVoltage);
    }

    /**
     * Returns the current control type.
     *
     * @return The current control type.
     */
    protected ControlType getCurrentControlType() {
        var control = motor.getAppliedControl();

        if (control instanceof StaticBrake) {
            return ControlType.BRAKE;
        } else if (control instanceof VoltageOut) {
            return ControlType.VOLTAGE;
        } else if (control instanceof TorqueCurrentFOC) {
            return ControlType.CURRENT;
        } else if (control instanceof DutyCycleOut) {
            return ControlType.DUTYCYCLE;
        } else if (isRunningPositionControl()) {
            return ControlType.POSITION;
        } else if (isRunningVelocityControl()) {
            return ControlType.VELOCITY;
        }

        return ControlType.COAST;
    }

    /**
     * Updates the passed-in MotorIOInputs structure with the latest sensor readings.
     *
     * @param inputs Motor input structure to populate.
     */
    @Override
    public void updateInputs(MotorIOInputs inputs) {
        inputs.connected = BaseStatusSignal.refreshAll(
                        position,
                        velocity,
                        supplyVoltage,
                        appliedVoltage,
                        supplyCurrent,
                        torqueCurrent,
                        temperature,
                        closedLoopError,
                        closedLoopReference,
                        closedLoopReferenceSlope)
                .isOK();

        disconnectAlerts[0].set(disconnectDebouncers[0].calculate(!inputs.connected));
        for (int i = 0; i < followers.length; i++) {
            disconnectAlerts[i + 1].set(disconnectDebouncers[i + 1].calculate(!followers[i].isConnected()));
        }

        inputs.position = position.getValue();
        inputs.velocity = velocity.getValue();
        inputs.supplyVoltage = supplyVoltage.getValue();
        inputs.appliedVoltage = appliedVoltage.getValue();
        inputs.supplyCurrent = supplyCurrent.getValue();
        inputs.torqueCurrent = torqueCurrent.getValue();
        inputs.temperature = temperature.getValue();
        inputs.numberOfMotors = numberOfMotors;
        inputs.rotorToSensorRatio = rotorToSensorRatio;
        inputs.sensorToMechanismRatio = sensorToMechanismRatio;
        inputs.rotorToMechanismRatio = rotorToMechanismRatio;
        inputs.motorTorqueConstant = motorTorqueConstant.isPresent() ? motorTorqueConstant.getAsDouble() : -1.0;
        inputs.effectiveCurrentLimit = getEffectiveCurrentLimit();

        // Interpret control-loop status signals conditionally based on current mode
        Double closedLoopErrorValue = closedLoopError.getValue();
        Double closedLoopTargetValue = closedLoopReference.getValue();

        boolean isRunningPositionControl = isRunningPositionControl();
        boolean isRunningMotionMagic = isRunningMotionMagic();
        boolean isRunningVelocityControl = isRunningVelocityControl();

        inputs.positionError = isRunningPositionControl ? Rotations.of(closedLoopErrorValue) : Rotations.zero();

        inputs.activeTrajectoryPosition = isRunningPositionControl && isRunningMotionMagic
                ? Rotations.of(closedLoopTargetValue)
                : Rotations.zero();

        inputs.goalPosition = isRunningPositionControl ? goalPosition : Rotations.zero();
        inputs.goalVelocity = isRunningVelocityControl ? goalVelocity : RotationsPerSecond.zero();

        if (isRunningVelocityControl) {
            inputs.velocityError = RotationsPerSecond.of(closedLoopErrorValue);
            inputs.activeTrajectoryVelocity = RotationsPerSecond.of(closedLoopTargetValue);
        } else if (isRunningPositionControl && isRunningMotionMagic) {
            var targetVelocity = closedLoopReferenceSlope.getValue();
            inputs.velocityError = RotationsPerSecond.of(targetVelocity - inputs.velocity.in(RotationsPerSecond));
            inputs.activeTrajectoryVelocity = RotationsPerSecond.of(targetVelocity);
        } else {
            inputs.velocityError = RotationsPerSecond.zero();
            inputs.activeTrajectoryVelocity = RotationsPerSecond.zero();
        }

        inputs.controlType = getCurrentControlType();
    }

    /** Returns the lowest of the stator and torque current limits */
    protected double getEffectiveCurrentLimit() {
        double minTorqueCurrentLimit = Math.min(
                Math.abs(currentConfig.TorqueCurrent.PeakForwardTorqueCurrent),
                Math.abs(currentConfig.TorqueCurrent.PeakReverseTorqueCurrent));

        if (!currentConfig.CurrentLimits.StatorCurrentLimitEnable) {
            return minTorqueCurrentLimit;
        }

        return Math.min(currentConfig.CurrentLimits.StatorCurrentLimit, minTorqueCurrentLimit);
    }

    /** Sets the motor to coast mode. */
    @Override
    public void runCoast() {
        motor.setControl(coastControl);
    }

    /** Sets the motor to brake mode. */
    @Override
    public void runBrake() {
        motor.setControl(brakeControl);
    }

    /**
     * Runs the motor using direct voltage control.
     *
     * @param voltage Desired voltage output.
     */
    @Override
    public void runVoltage(Voltage voltage) {
        motor.setControl(voltageControl.withOutput(voltage));
    }

    /**
     * Runs the motor with a specified current output.
     *
     * @param current Desired torque-producing current.
     */
    @Override
    public void runCurrent(Current current) {
        motor.setControl(currentControl.withOutput(current).withMaxAbsDutyCycle(1.0));
    }

    /**
     * Runs the motor with a specified current output and duty cycle.
     *
     * @param current Desired torque-producing current.
     * @param dutyCycle Desired dutycycle of current output, limiting top speed
     */
    @Override
    public void runCurrent(Current current, double dutyCycle) {
        double dutyCyclePercent = Math.clamp(dutyCycle, 0.0, 1.0);
        motor.setControl(currentControl.withOutput(current).withMaxAbsDutyCycle(dutyCyclePercent));
    }

    /**
     * Runs the motor using duty cycle (percentage of available voltage).
     *
     * @param dutyCycle Fractional output between -1 and 1.
     */
    @Override
    public void runDutyCycle(double dutyCycle, boolean ignoringSoftLimits) {
        double dutyCyclePercent = Math.clamp(dutyCycle, -1.0, 1.0);
        motor.setControl(dutyCycleControl.withOutput(dutyCyclePercent).withIgnoreSoftwareLimits(ignoringSoftLimits));
    }

    /**
     * Runs the motor to a specific position.
     *
     * @param position Target position.
     * @param slot PID slot index.
     */
    @Override
    public void runPosition(Angle position, PIDSlot slot) {
        this.goalPosition = position;
        motor.setControl(positionControl.withPosition(position).withSlot(slot.getNum()));
    }

    /**
     * Runs the motor to a specific position using a Motion Magic request with cruise velocity and
     * acceleration.
     *
     * @param position Target position.
     * @param slot PID slot index.
     * @param cruiseVelocity Motion Magic cruise velocity.
     * @param acceleration Motion Magic acceleration.
     */
    @Override
    public void runPosition(
            Angle position, PIDSlot slot, AngularVelocity cruiseVelocity, AngularAcceleration acceleration) {
        double newCruise = cruiseVelocity.in(RotationsPerSecond);
        double newAccel = acceleration.in(RotationsPerSecondPerSecond);

        queueMotionMagicConfigUpdate(newCruise, newAccel);

        this.goalPosition = position;
        motor.setControl(positionControl.withPosition(position).withSlot(slot.getNum()));
    }

    /**
     * Runs the motor to a specific position without a motion profile.
     *
     * @param position Target position.
     * @param slot PID slot index.
     */
    @Override
    public void runUnprofiledPosition(Angle position, PIDSlot slot) {
        this.goalPosition = position;
        motor.setControl(unprofiledPositionControl.withPosition(position).withSlot(slot.getNum()));
    }

    /**
     * Runs the motor at a target velocity.
     *
     * @param velocity Desired velocity.
     * @param slot PID slot index.
     */
    @Override
    public void runVelocity(AngularVelocity velocity, PIDSlot slot) {
        goalVelocity = velocity;
        motor.setControl(velocityControl.withVelocity(velocity).withSlot(slot.getNum()));
    }

    /**
     * Runs the motor at a target velocity using a Motion Magic velocity request that ramps to the
     * target velocity using the provided Motion Magic acceleration.
     *
     * @param velocity Desired velocity.
     * @param acceleration Motion Magic acceleration used to ramp to target velocity.
     * @param slot PID slot index.
     */
    @Override
    public void runVelocity(AngularVelocity velocity, AngularAcceleration acceleration, PIDSlot slot) {
        double newAccel = acceleration.in(RotationsPerSecondPerSecond);

        queueMotionMagicConfigUpdate(lastRequestedMmCruiseVelocity, newAccel);

        goalVelocity = velocity;
        motor.setControl(mmVelocityControl.withVelocity(velocity).withSlot(slot.getNum()));
    }

    /**
     * Sets the motor's internal encoder to interpret the current mechanism position as "position".
     * For example, if you call MotorIOTalonFX.setEncoderPosition(Rotations.of(0.0)), the motor's
     * internal encoder will read the current mechanism position as zero.
     *
     * @param position The new encoder reading for the current mechanism position.
     */
    @Override
    public void setEncoderPosition(Angle position) {
        updateThread.ctreCheckErrorAndRetry(() -> motor.setPosition(position)).exceptionally(ex -> {
            LOGGER.log(java.util.logging.Level.SEVERE, ex.toString(), ex);
            return null;
        });
    }

    @Override
    public void setSupplyCurrentLimit(Current currentLimit) {
        double currentLimitAmps = Math.abs(currentLimit.in(Amps));
        currentConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        currentConfig.CurrentLimits.SupplyCurrentLimit = currentLimitAmps;
        currentConfig.CurrentLimits.SupplyCurrentLowerLimit = currentLimitAmps;

        updateThread
                .ctreCheckErrorAndRetry(() -> {
                    StatusCode status = motor.getConfigurator().apply(currentConfig);
                    if (!status.isOK()) {
                        return status;
                    }

                    for (TalonFX follower : followers) {
                        status = follower.getConfigurator().apply(currentConfig);
                        if (!status.isOK()) {
                            return status;
                        }
                    }

                    return StatusCode.OK;
                })
                .exceptionally(ex -> {
                    LOGGER.log(java.util.logging.Level.SEVERE, ex.toString(), ex);
                    return null;
                });
    }

    private void queueMotionMagicConfigUpdate(double cruiseVelocity, double acceleration) {
        if (cruiseVelocity == lastRequestedMmCruiseVelocity && acceleration == lastRequestedMmAcceleration) {
            return;
        }

        lastRequestedMmCruiseVelocity = cruiseVelocity;
        lastRequestedMmAcceleration = acceleration;
        currentConfig.MotionMagic.MotionMagicCruiseVelocity = cruiseVelocity;
        currentConfig.MotionMagic.MotionMagicAcceleration = acceleration;

        MotionMagicConfigs mmConfig = new MotionMagicConfigs();
        mmConfig.MotionMagicCruiseVelocity = cruiseVelocity;
        mmConfig.MotionMagicAcceleration = acceleration;

        updateThread
                .ctreCheckErrorAndRetry(() -> motor.getConfigurator().apply(mmConfig, 0.05))
                .thenRun(() -> {
                    lastAppliedMmCruiseVelocity = cruiseVelocity;
                    lastAppliedMmAcceleration = acceleration;
                })
                .exceptionally(ex -> {
                    LOGGER.log(
                            java.util.logging.Level.WARNING, "Failed to apply MotionMagic config asynchronously", ex);
                    return null;
                });
    }

    private void setPIDSlot0(PID pid) {
        currentConfig
                .Slot0
                .withKP(pid.P())
                .withKI(pid.I())
                .withKD(pid.D())
                .withKA(pid.A())
                .withKV(pid.V())
                .withKG(pid.G())
                .withKS(pid.S());

        updateThread
                .ctreCheckErrorAndRetry(() -> motor.getConfigurator().apply(currentConfig))
                .exceptionally(ex -> {
                    LOGGER.log(java.util.logging.Level.SEVERE, ex.toString(), ex);
                    return null;
                });
    }

    private void setPIDSlot1(PID pid) {
        currentConfig
                .Slot1
                .withKP(pid.P())
                .withKI(pid.I())
                .withKD(pid.D())
                .withKA(pid.A())
                .withKV(pid.V())
                .withKG(pid.G())
                .withKS(pid.S());

        updateThread
                .ctreCheckErrorAndRetry(() -> motor.getConfigurator().apply(currentConfig))
                .exceptionally(ex -> {
                    LOGGER.log(java.util.logging.Level.SEVERE, ex.toString(), ex);
                    return null;
                });
    }

    private void setPIDSlot2(PID pid) {
        currentConfig
                .Slot2
                .withKP(pid.P())
                .withKI(pid.I())
                .withKD(pid.D())
                .withKA(pid.A())
                .withKV(pid.V())
                .withKG(pid.G())
                .withKS(pid.S());

        updateThread
                .ctreCheckErrorAndRetry(() -> motor.getConfigurator().apply(currentConfig))
                .exceptionally(ex -> {
                    LOGGER.log(java.util.logging.Level.SEVERE, ex.toString(), ex);
                    return null;
                });
    }

    @Override
    public void setPID(PIDSlot slot, PID pid) {
        switch (slot) {
            case SLOT_0 -> setPIDSlot0(pid);
            case SLOT_1 -> setPIDSlot1(pid);
            case SLOT_2 -> setPIDSlot2(pid);
        }
    }

    /**
     * Sets the motor's operating parameters, including the number of motors, rotor-to-sensor ratio,
     * sensor-to-mechanism ratio, and optional motor torque constant.
     *
     * @param numberOfMotors Number of motors associated with this motor object (leader + all
     *     followers)
     * @param rotorToSensorRatio Sets the ratio of rotor rotations to the motor's internal encoder
     *     rotations
     * @param sensorToMechanismRation Sets the ratio of the motor's internal encoder rotations to
     *     mechanism rotations
     * @param motorTorqueConstant Optional motor torque constant Kt ((N*m)/A)
     */
    private void setMotorParameters(
            int numberOfMotors,
            double rotorToSensorRatio,
            double sensorToMechanismRation,
            OptionalDouble motorTorqueConstant) {
        this.numberOfMotors = numberOfMotors;
        this.rotorToSensorRatio = rotorToSensorRatio;
        this.sensorToMechanismRatio = sensorToMechanismRation;
        this.rotorToMechanismRatio = rotorToSensorRatio * sensorToMechanismRatio;
        this.motorTorqueConstant = motorTorqueConstant;
    }

    @Override
    public void close() {
        motor.close();
        for (TalonFX follower : followers) {
            follower.close();
        }

        updateThread.close();
    }
}
