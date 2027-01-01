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

import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import frc.lib.util.Device.CAN;
import org.wpilib.math.system.DCMotor;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

/**
 * Abstraction for a simulated CTRE TalonFX motor implementing the {@link MotorIOSim} interface.
 * Wraps motor setup, control modes, telemetry polling, and error handling.
 */
public class MotorIOTalonFXSim extends MotorIOTalonFX implements MotorIOSim<TalonFXConfiguration> {
    private TalonFXSimState simState;

    /**
     * Constructs and initializes a TalonFX motor simulation.
     *
     * @param name The name of the motor(s)
     * @param motorType The motor type (e.g. X44, X60). This should match motorModel.
     * @param motorModel The bare (i.e. unreduced) qty 1 {@link DCMotor} object representing the
     *     motor, often constructed through DCMotor.getX(1). For example,
     *     DCMotor.getKrakenX60Foc(1).
     * @param config Configuration to apply to the motor(s)
     * @param main CAN ID of the main motor
     * @param followerData Configuration data for the follower(s), with numMotors = followerLength + 1
     */
    public MotorIOTalonFXSim(
            String name,
            MotorType motorType,
            DCMotor motorModel,
            TalonFXConfiguration config,
            CAN main,
            TalonFXFollower... followerData) {
        super(name, motorModel, config, main, followerData);

        simState = super.motor.getSimState();
        // The motor type is required for CTRE sim to properly simulate electrical performance
        simState.setMotorType(motorType);
    }

    @Override
    public double getRotorToMechanismRatio() {
        return super.getRotorToMechanismRatio();
    }

    /**
     * Setter for the position of the mechanism associated with this motor group, typically taken
     * from a WPILib mechanism simulation
     *
     * @param position The new mechanism position (in mechanism-space)
     */
    @Override
    public void setMechanismPosition(Angle position) {
        simState.setRawRotorPosition(position.times(getRotorToMechanismRatio()));
    }

    /**
     * Setter for the velocity of the mechanism associated with this motor group, typically taken
     * from a WPILib mechanism simulation
     *
     * @param velocity The new mechanism velocity (in mechanism-space)
     */
    @Override
    public void setMechanismVelocity(AngularVelocity velocity) {
        simState.setRotorVelocity(velocity.times(getRotorToMechanismRatio()));
    }

    /**
     * Setter for the acceleration of the mechanism associated with this motor group, typically
     * taken from a WPILib mechanism simulation
     *
     * @param acceleration The new mechanism acceleration (in mechanism-space)
     */
    @Override
    public void setMechanismAcceleration(AngularAcceleration acceleration) {
        simState.setRotorAcceleration(acceleration.times(getRotorToMechanismRatio()));
    }

    @Override
    public void updateInputs(MotorIOInputs inputs) {
        Voltage supplyVoltage = Volts.of(RobotController.getBatteryVoltage());
        simState.setSupplyVoltage(supplyVoltage.in(Volts));

        inputs.connected = BaseStatusSignal.refreshAll(
                        super.position,
                        super.velocity,
                        super.supplyVoltage,
                        super.appliedVoltage,
                        super.supplyCurrent,
                        super.torqueCurrent,
                        super.temperature,
                        super.closedLoopError,
                        super.closedLoopReference,
                        super.closedLoopReferenceSlope)
                .isOK();

        updateFaults(inputs);
        updateConfigAlert();

        inputs.position = super.position.getValue();
        inputs.velocity = super.velocity.getValue();
        inputs.supplyVoltage = supplyVoltage;
        inputs.appliedVoltage = simState.getMotorVoltageMeasure();
        inputs.supplyCurrent = simState.getSupplyCurrentMeasure();
        inputs.torqueCurrent = simState.getTorqueCurrentMeasure();
        inputs.temperature = super.temperature.getValue();
        inputs.numberOfMotors = super.getNumberOfMotors();
        inputs.rotorToSensorRatio = super.getRotorToSensorRatio();
        inputs.sensorToMechanismRatio = super.getSensorToMechanismRatio();
        inputs.rotorToMechanismRatio = super.getRotorToMechanismRatio();
        inputs.motorTorqueConstant = super.getMotorTorqueConstant().isPresent()
                ? super.getMotorTorqueConstant().getAsDouble()
                : -1.0;
        inputs.effectiveCurrentLimit = getEffectiveCurrentLimit();

        // Interpret control-loop status signals conditionally based on current mode
        Double closedLoopErrorValue = super.closedLoopError.getValue();
        Double closedLoopTargetValue = super.closedLoopReference.getValue();

        boolean isRunningPositionControl = super.isRunningPositionControl();
        boolean isRunningMotionMagic = super.isRunningMotionMagic();
        boolean isRunningVelocityControl = super.isRunningVelocityControl();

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
}
