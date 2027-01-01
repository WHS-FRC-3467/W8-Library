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

package frc.lib.actuators.flywheel;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import frc.lib.actuators.MotorSimCalcs;
import frc.lib.io.motor.MotorIOSim;
import frc.lib.util.BatteryModel;
import java.util.function.Consumer;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import org.wpilib.util.Color;

/**
 * A simulated implementation of the FlywheelActuator abstract class that uses FlywheelSim to
 * simulate the behavior of a flywheel mechanism.
 *
 * @param <ConfigType> the type which holds the MotorIO implementation's config
 */
public class FlywheelActuatorSim<ConfigType> extends FlywheelActuator<ConfigType> {
    // Must be the same object as {@code super.io}
    private final MotorIOSim<ConfigType> simIO;

    private final DCMotor motorGroup;
    private final MomentOfInertia momentOfInertia;
    private FlywheelSim sim;
    // Coulomb friction as a motor voltage
    private final double frictionVolts;
    private final FlywheelActuatorVisualizer visualizer;
    private final AngularVelocity tolerance;
    private double rotorToMechanismRatio;
    private final int numMotors;

    private Time lastTime = RobotController.getMeasureTime();
    private AngularVelocity lastVelocity = RadiansPerSecond.zero();
    private Angle simPosition = Radians.zero();

    /**
     * Constructs a simulated flywheel mechanism with the given parameters.
     *
     * @param name Name of the flywheel mechanism
     * @param io MotorIOSim implementation (e.g. TalonFX) for the flywheel
     * @param motorGroup The bare (unreduced) DCMotor model representing the entire motor group,
     *     including the leaders + all followers. For example, DCMotor.getKrakenX60Foc(numMotors)
     *     for numMotors -- this is the same numMotors provided as a separate parameter in this
     *     call. The gear reduction is applied separately, internal to this object, using the
     *     provided ratio.
     * @param rotorToMechanismRatio The ratio of the rotor to mechanism movement. This value should
     *     match what is provided in the MotorIO implementation's config object. An error will be thrown
     *     if the MotorIO implementation reports a different ratio than what is provided here.
     * @param numMotors The number of motors (leader + all followers) utilized in this mechanism.
     *     This is the same value provided separately to the motor parameter. Additionally, this
     *     parameter should match what is provided in the MotorIO implementation's config object.
     *     An error will be thrown if the MotorIO implementation reports a different number than what
     *     is provided here.
     * @param momentOfInertia The moment of inertia of the flywheel in kg*m^2
     * @param tolerance The acceptable angular velocity error tolerance for the flywheel in rad/s
     */
    public FlywheelActuatorSim(
            String name,
            MotorIOSim<ConfigType> io,
            DCMotor motorGroup,
            double rotorToMechanismRatio,
            int numMotors,
            MomentOfInertia momentOfInertia,
            AngularVelocity tolerance) {
        this(name, io, motorGroup, rotorToMechanismRatio, numMotors, momentOfInertia, tolerance, 0.0);
    }

    /**
     * Constructs a simulated flywheel mechanism with friction.
     *
     * @param name Name of the flywheel mechanism
     * @param io MotorIOSim implementation (e.g. TalonFX) for the flywheel
     * @param motorGroup The bare (unreduced) DCMotor model representing the entire motor group,
     *     including the leaders + all followers. For example, DCMotor.getKrakenX60Foc(numMotors)
     *     for numMotors -- this is the same numMotors provided as a separate parameter in this
     *     call. The gear reduction is applied separately, internal to this object, using the
     *     provided ratio.
     * @param rotorToMechanismRatio The ratio of the rotor to mechanism movement. This value should
     *     match what is provided in the MotorIO implementation's config object. An error will be thrown
     *     if the MotorIO implementation reports a different ratio than what is provided here.
     * @param numMotors The number of motors (leader + all followers) utilized in this mechanism.
     *     This is the same value provided separately to the motor parameter. Additionally, this
     *     parameter should match what is provided in the MotorIO implementation's config object.
     *     An error will be thrown if the MotorIO implementation reports a different number than what
     *     is provided here.
     * @param momentOfInertia The moment of inertia of the flywheel in kg*m^2
     * @param tolerance The acceptable angular velocity error tolerance for the flywheel in rad/s
     * @param frictionVolts Coulomb friction in the mechanism, as a motor voltage
     */
    public FlywheelActuatorSim(
            String name,
            MotorIOSim<ConfigType> io,
            DCMotor motorGroup,
            double rotorToMechanismRatio,
            int numMotors,
            MomentOfInertia momentOfInertia,
            AngularVelocity tolerance,
            double frictionVolts) {
        super(name, io);

        if (!Double.isFinite(rotorToMechanismRatio) || rotorToMechanismRatio <= 0.0) {
            throw new IllegalArgumentException("Rotor-to-mechanism ratio must be greater than zero and finite.");
        }

        if (numMotors < 1) {
            throw new IllegalArgumentException(
                    "Number of motors in the motor group must be greater than or equal to one.");
        }

        if (momentOfInertia.lte(KilogramSquareMeters.zero()))
            throw new IllegalArgumentException("momentOfInertia must be greater than zero!");

        this.simIO = io;
        this.rotorToMechanismRatio = rotorToMechanismRatio;
        this.numMotors = numMotors;
        this.tolerance = tolerance;
        this.frictionVolts = MotorSimCalcs.requireValidFrictionVolts(frictionVolts);

        this.motorGroup = motorGroup;
        this.momentOfInertia = momentOfInertia;
        sim = createSim();

        visualizer = new FlywheelActuatorVisualizer(name);
    }

    private FlywheelSim createSim() {
        /*
         * Both the sim API and plant require an unreduced DCMotor object with the proper number of motors to properly
         * model the gearbox; gearing is manually applied.
         */
        return new FlywheelSim(
                Models.angularVelocityFromPhysicalConstants(
                        motorGroup, momentOfInertia.in(KilogramSquareMeters), rotorToMechanismRatio),
                motorGroup);
    }

    /**
     * {@inheritDoc}
     *
     * <p>If this changes the rotor-to-mechanism ratio, the physics simulation is rebuilt with the new
     * ratio, keeping the mechanism's velocity.
     */
    @Override
    public void reconfigure(Consumer<ConfigType> modifier) {
        double previousRatio = simIO.getRotorToMechanismRatio();
        super.reconfigure(modifier);
        double newRatio = simIO.getRotorToMechanismRatio();

        if (newRatio != previousRatio) {
            double velocity = sim.getAngularVelocity();
            rotorToMechanismRatio = newRatio;
            sim = createSim();
            sim.setAngularVelocity(velocity);
        }
    }

    @Override
    public void periodic() {
        Time currentTime = RobotController.getMeasureTime();
        double deltaTime = currentTime.minus(lastTime).in(Seconds);

        double batteryVolts = RobotController.getBatteryVoltage();
        double appliedVolts = Math.clamp(inputs.appliedVoltage.in(Volts), -batteryVolts, batteryVolts);
        double velocityBefore = sim.getAngularVelocity();

        // Uses FlywheelSim#setInput rather than FlywheelSim#setInputVoltage as setInputVoltage clamps to the current
        // battery voltage, which friction may overpower as it is an external force.
        sim.setInput(MotorSimCalcs.frictionInputVolts(appliedVolts, 0.0, velocityBefore, frictionVolts));
        sim.update(deltaTime);
        if (MotorSimCalcs.frictionStops(velocityBefore, sim.getAngularVelocity(), appliedVolts, 0.0, frictionVolts)) {
            sim.setAngularVelocity(0.0);
        }

        /*
         * Calculate the motor group's supply current for BatteryModel loading.
         * PowerProfiler independently reports CTRE's simulated supply current,
         * so the two estimates may differ. The MotorSimCalcs estimate is treated
         * as authoritative for battery simulation.
         */
        double supplyCurrentAmps = MotorSimCalcs.getSupplyCurrentAmps(
                        RobotController.getBatteryVoltage(),
                        inputs.appliedVoltage.in(Volts),
                        inputs.torqueCurrent.in(Amps))
                * numMotors;
        BatteryModel.addCurrentLoad(supplyCurrentAmps);

        // Angular displacement kinematic equation (trapezoidal integration of theta)
        AngularVelocity currentVelocity = RadiansPerSecond.of(sim.getAngularVelocity());
        Angle positionChange =
                lastVelocity.plus(currentVelocity).times(Seconds.of(deltaTime)).times(0.5);

        // Finite difference rather than FlywheelSim#getAngularAcceleration, which evaluates A·x + B·u with the
        // friction-adjusted input and would report a spurious acceleration on the step friction stops the wheel.
        AngularAcceleration currentAcceleration;
        if (deltaTime > 0) {
            currentAcceleration = currentVelocity.minus(lastVelocity).div(Seconds.of(deltaTime));
        } else {
            currentAcceleration = RadiansPerSecondPerSecond.zero();
        }

        lastTime = currentTime;
        simPosition = simPosition.plus(positionChange);
        lastVelocity = currentVelocity;

        simIO.setMechanismPosition(simPosition);
        simIO.setMechanismVelocity(currentVelocity);
        simIO.setMechanismAcceleration(currentAcceleration);

        /*
         * Enforce consistency between the gear ratio and number of motors used to construct this mechanism's state-space model and that
         * reported by its corresponding MotorIO implementation; after the first mechanism.periodic() call below, the corresponding MotorIO
         * implementation's updateInputs() method will also be called, thereby correctly setting the motor parameters (e.g. rotorToMechanismRatio)
         * in the MotorIO.MotorIOInputs structure. Before then, these MotorInputs parameters will have their default values from the MotorIO interface
         * (e.g. rotorToMechanismRatio = 1.0, numMotors = 1).
         *
         * Note that including the motor parameters as inputs rather than IO getters is for consistency with replay.
         */
        super.periodic();

        if (!Double.isFinite(getRotorToMechanismRatio())
                || getRotorToMechanismRatio() <= 0.0
                || Math.abs(rotorToMechanismRatio - getRotorToMechanismRatio()) > 1e-6) {
            throw new IllegalStateException(String.format(
                    "Inconsistent/invalid rotor-to-mechanism ratio: "
                            + "MotorIO reports %.6f, simulation configured %.6f",
                    getRotorToMechanismRatio(), rotorToMechanismRatio));
        }

        if (numMotors != getNumberOfMotors()) {
            throw new IllegalStateException(String.format(
                    "Inconsistent motor count: " + "MotorIO reports %d, simulation configured %d",
                    getNumberOfMotors(), numMotors));
        }

        visualizer.setAngle(inputs.position);
        if (inputs.velocityError != null && inputs.velocityError.isNear(RadiansPerSecond.zero(), tolerance)) {
            visualizer.setColor(Color.GREEN);
        } else {
            visualizer.setColor(Color.BLACK);
        }
    }

    @Override
    public void setEncoderPosition(Angle position) {
        if (simIO.isMovedByPhysics()) {
            // Only changes what the encoder reads, as on the real robot
            super.setEncoderPosition(position);
            return;
        }
        simPosition = position;
    }
}
