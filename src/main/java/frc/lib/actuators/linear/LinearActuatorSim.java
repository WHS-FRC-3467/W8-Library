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

package frc.lib.actuators.linear;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import frc.lib.actuators.MotorSimCalcs;
import frc.lib.io.motor.MotorIOSim;
import frc.lib.util.BatteryModel;
import java.util.function.Consumer;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.Time;

/**
 * A simulated implementation of the LinearActuator class that uses ElevatorSim to simulate the
 * behavior of a linear mechanism at any orientation. The orientation's pitch component (Y-axis
 * rotation) determines the angle from horizontal, affecting gravity simulation.
 *
 * @param <ConfigType> the type which holds the MotorIO implementation's config
 */
public class LinearActuatorSim<ConfigType> extends LinearActuator<ConfigType> {
    // Must be the same object as {@code super.io}
    private final MotorIOSim<ConfigType> simIO;

    private final DCMotor motorGroup;
    private final Mass mass;
    private final boolean useGravity;
    private final LinearMechCharacteristics characteristics;
    private ElevatorSim sim;
    // Coulomb friction as a motor voltage
    private final double frictionVolts;

    // Gravity as the motor voltage that would produce the same carriage acceleration; zero when the
    // sim does not simulate gravity
    private double gravityVolts;

    private Time lastTime = RobotController.getMeasureTime();
    private AngularVelocity lastVelocity = RadiansPerSecond.zero();
    private double rotorToMechanismRatio;
    private final int numMotors;

    /**
     * Creates a new LinearActuatorSim.
     *
     * @param name The name of the mechanism
     * @param io The motor IO simulation
     * @param motorGroup The bare (unreduced) DCMotor model representing the entire motor group,
     *     including the leaders + all followers. For example, DCMotor.getKrakenX60Foc(numMotors)
     *     for numMotors -- this is the same numMotors provided as a separate parameter in this
     *     call. Gear reduction is applied separately, internal to this object, using the
     *     provided ratio.
     * @param rotorToMechanismRatio The ratio of the rotor to mechanism movement. This value should
     *     match what is provided in the MotorIO implementation's config object. An error will be thrown
     *     if the MotorIO implementation reports a different ratio than what is provided here.
     * @param numMotors The number of motors (leader + all followers) utilized in this mechanism.
     *     This is the same value provided separately to the motor parameter. Additionally, this
     *     parameter should match what is provided in the MotorIO implementation's config object.
     *     An error will be thrown if the MotorIO implementation reports a different number than what
     *     is provided here.
     * @param mass The mass of the carriage
     * @param useGravity Whether to simulate gravity effects (applies when orientation is vertical)
     * @param characteristics The mechanism characteristics including orientation
     */
    public LinearActuatorSim(
            String name,
            MotorIOSim<ConfigType> io,
            DCMotor motorGroup,
            double rotorToMechanismRatio,
            int numMotors,
            Mass mass,
            Boolean useGravity,
            LinearMechCharacteristics characteristics) {
        this(name, io, motorGroup, rotorToMechanismRatio, numMotors, mass, useGravity, characteristics, 0.0);
    }

    /**
     * Creates a new LinearActuatorSim with friction.
     *
     * @param name The name of the mechanism
     * @param io The motor IO simulation
     * @param motorGroup The bare (unreduced) DCMotor model representing the entire motor group,
     *     including the leaders + all followers. For example, DCMotor.getKrakenX60Foc(numMotors)
     *     for numMotors -- this is the same numMotors provided as a separate parameter in this
     *     call. Gear reduction is applied separately, internal to this object, using the
     *     provided ratio.
     * @param rotorToMechanismRatio The ratio of the rotor to mechanism movement. This value should
     *     match what is provided in the MotorIO implementation's config object. An error will be thrown
     *     if the MotorIO implementation reports a different ratio than what is provided here.
     * @param numMotors The number of motors (leader + all followers) utilized in this mechanism.
     *     This is the same value provided separately to the motor parameter. Additionally, this
     *     parameter should match what is provided in the MotorIO implementation's config object.
     *     An error will be thrown if the MotorIO implementation reports a different number than what
     *     is provided here.
     * @param mass The mass of the carriage
     * @param useGravity Whether to simulate gravity effects (applies when orientation is vertical)
     * @param characteristics The mechanism characteristics including orientation
     * @param frictionVolts Coulomb friction in the mechanism, as a motor voltage
     */
    public LinearActuatorSim(
            String name,
            MotorIOSim<ConfigType> io,
            DCMotor motorGroup,
            double rotorToMechanismRatio,
            int numMotors,
            Mass mass,
            Boolean useGravity,
            LinearMechCharacteristics characteristics,
            double frictionVolts) {
        super(name, characteristics, io);

        if (!Double.isFinite(rotorToMechanismRatio) || rotorToMechanismRatio <= 0.0) {
            throw new IllegalArgumentException("Rotor-to-mechanism ratio must be greater than zero and finite.");
        }

        if (numMotors < 1) {
            throw new IllegalArgumentException(
                    "Number of motors in the motor group must be greater than or equal to one.");
        }

        this.simIO = io;

        this.rotorToMechanismRatio = rotorToMechanismRatio;
        this.numMotors = numMotors;
        this.frictionVolts = MotorSimCalcs.requireValidFrictionVolts(frictionVolts);

        this.motorGroup = motorGroup;
        this.mass = mass;
        this.useGravity = useGravity;
        this.characteristics = characteristics;
        sim = createSim();
    }

    /** Builds the physics sim, and the gravity voltage that must match it, for the current ratio. */
    private ElevatorSim createSim() {
        // Carriage acceleration per input volt: the B term Models.elevatorFromPhysicalConstants
        // builds the sim's plant with
        double accelerationPerVolt = rotorToMechanismRatio
                * motorGroup.Kt
                / (motorGroup.R * characteristics.drumRadius().in(Meters) * mass.in(Kilograms));
        gravityVolts = useGravity ? -MotorSimCalcs.GRAVITY_METERS_PER_SECOND_SQUARED / accelerationPerVolt : 0.0;

        /*
         * Both the underlying plant and sim API require an unreduced DCMotor object with the proper number of
         * motors to properly model the gearbox; gearing is manually applied.
         *
         * Note: ElevatorSim assumes vertical orientation for gravity simulation.
         * The visualization and 3D pose will correctly reflect any orientation angle,
         * but physics simulation is most accurate when useGravity=true and orientation
         * is vertical (pitch = -90° for upward, 90° for downward), or when useGravity=false for
         * horizontal mechanisms.
         */
        return new ElevatorSim(
                motorGroup,
                rotorToMechanismRatio,
                mass.in(Kilograms),
                characteristics.drumRadius().in(Meters),
                characteristics.minDistance().in(Meters),
                characteristics.maxDistance().in(Meters),
                useGravity,
                characteristics.startingDistance().in(Meters));
    }

    /**
     * {@inheritDoc}
     *
     * <p>If this changes the rotor-to-mechanism ratio, the physics simulation is rebuilt with the new
     * ratio, keeping the mechanism's position and velocity.
     */
    @Override
    public void reconfigure(Consumer<ConfigType> modifier) {
        double previousRatio = simIO.getRotorToMechanismRatio();
        super.reconfigure(modifier);
        double newRatio = simIO.getRotorToMechanismRatio();

        if (newRatio != previousRatio) {
            double position = sim.getPosition();
            double velocity = sim.getVelocity();
            rotorToMechanismRatio = newRatio;
            sim = createSim();
            sim.setState(position, velocity);
        }
    }

    @Override
    public void periodic() {
        Time currentTime = RobotController.getMeasureTime();
        double deltaTime = currentTime.minus(lastTime).in(Seconds);

        // Note: ElevatorSim internally simulates gravity for vertical mechanisms (pitch = -90° for
        // upward, 90° for downward), matching the convention in LinearActuator.java.
        // For non-vertical mechanisms, the gravity simulation is an approximation since
        // ElevatorSim doesn't support dynamic gravity angle changes.
        // The visualization and 3D pose correctly reflect the orientation, but physics
        // simulation uses the orientation set at construction time.
        // For accurate physics at arbitrary angles, consider using a custom LinearSystemSim.
        double batteryVolts = RobotController.getBatteryVoltage();
        double appliedVolts = Math.clamp(inputs.appliedVoltage.in(Volts), -batteryVolts, batteryVolts);
        double velocityBefore = sim.getVelocity();

        // Uses ElevatorSim#setInput rather than ElevatorSim#setInputVoltage as setInputVoltage clamps to the current
        // battery voltage, which friction may overpower as it is an external force.
        sim.setInput(MotorSimCalcs.frictionInputVolts(appliedVolts, gravityVolts, velocityBefore, frictionVolts));
        sim.update(deltaTime);
        if (MotorSimCalcs.frictionStops(velocityBefore, sim.getVelocity(), appliedVolts, gravityVolts, frictionVolts)) {
            sim.setState(sim.getPosition(), 0.0);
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

        AngularVelocity currentVelocity = toAngle(Meters.of(sim.getVelocity())).per(Seconds);
        AngularAcceleration currentAcceleration;
        if (deltaTime > 0) {
            currentAcceleration = currentVelocity.minus(lastVelocity).div(Seconds.of(deltaTime));
        } else {
            currentAcceleration = RadiansPerSecondPerSecond.zero();
        }

        lastTime = currentTime;
        lastVelocity = currentVelocity;

        simIO.setMechanismPosition(toAngle(Meters.of(sim.getPosition())));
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
    }

    @Override
    public void setEncoderPosition(Angle position) {
        if (simIO.isMovedByPhysics()) {
            // Only changes what the encoder reads, as on the real robot
            super.setEncoderPosition(position);
            return;
        }
        sim.setState(toDistance(position).in(Meters), sim.getVelocity());
    }
}
