// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.actuators.rotary;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RadiansPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import frc.lib.actuators.MotorSimCalcs;
import frc.lib.actuators.SimFriction;
import frc.lib.io.absoluteencoder.AbsoluteEncoderIOSim;
import frc.lib.io.motor.MotorIOSim;
import frc.lib.util.BatteryModel;
import java.util.Optional;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;

/**
 * A simulated implementation of the RotaryActuator base class that uses SingleJointedArmSim to
 * simulate the behavior of a rotary mechanism.
 */
public class RotaryActuatorSim extends RotaryActuator<MotorIOSim, AbsoluteEncoderIOSim> {
    // Matches the gravitational acceleration SingleJointedArmSim uses
    private static final double GRAVITY_METERS_PER_SECOND_SQUARED = 9.8;

    private final SingleJointedArmSim sim;
    private final SimFriction friction;
    private final SimFriction.Plant plant = new ArmPlant();

    // Angular acceleration per input volt: the B term of the sim's plant
    private final double accelerationPerVolt;
    // Gravity's angular acceleration at horizontal, which SingleJointedArmSim scales by cos(angle);
    // zero when the sim does not simulate gravity
    private final double gravityAccelerationAtHorizontal;

    private Time lastTime = RobotController.getMeasureTime();
    private AngularVelocity lastVelocity = RadiansPerSecond.zero();
    private final double rotorToMechanismRatio;
    private final int numMotors;

    /**
     * Constructs a simulated rotary mechanism with the given parameters.
     *
     * @param name Name of the rotary mechanism
     * @param io MotorIOSim implementation (e.g. TalonFX) for the rotor
     * @param motor The bare (unreduced) DCMotor model representing the entire motor group,
     *     including the leaders + all followers. For example, DCMotor.getKrakenX60Foc(numMotors)
     *     for numMotors -- this is the same numMotors provided as a separate parameter in this
     *     call. Gear reduction is applied separately, internal to this simulation, using the
     *     provided ratio.
     * @param rotorToMechanismRatio The ratio of the rotor to mechanism movement. This value should
     *     match what is provided in MotorIO implementation's config file. An error will be thrown
     *     if the MotorIO implementation reports a different ratio than what is provided here.
     * @param numMotors The number of motors (leader + all followers) utilized in this mechanism.
     *     This is the same value provided separately to the motor parameter. Additionally, this
     *     parameter should match what is provided in MotorIO implementation's config file. An error
     *     will be thrown if the MotorIO implementation reports a different number than what is
     *     provided here.
     * @param momentOfInertia The moment of inertia of the rotor in kg*m^2
     * @param useGravity Whether to simulate gravity effects (applies when orientation is vertical).
     *     Ignored when the mechanism is unbounded
     * @param characteristics RotaryMechCharacteristics object containing arm length, min/max
     *     angles, starting angle, and axis. Empty for an unbounded mechanism, which is simulated
     *     with no angle limits, no gravity and a starting angle of zero
     * @param absoluteEncoder Optional AbsoluteEncoderIOSim implementation for absolute encoder
     *     feedback
     * @param encoderName Name of the absolute encoder (used for logging)
     */
    public RotaryActuatorSim(
            String name,
            MotorIOSim io,
            DCMotor motor,
            double rotorToMechanismRatio,
            int numMotors,
            MomentOfInertia momentOfInertia,
            Boolean useGravity,
            Optional<RotaryMechCharacteristics> characteristics,
            Optional<AbsoluteEncoderIOSim> absoluteEncoder,
            String encoderName) {
        this(
                name,
                io,
                motor,
                rotorToMechanismRatio,
                numMotors,
                momentOfInertia,
                useGravity,
                characteristics,
                absoluteEncoder,
                encoderName,
                SimFriction.NONE);
    }

    /**
     * Constructs a simulated rotary mechanism with friction.
     *
     * @param name Name of the rotary mechanism
     * @param io MotorIOSim implementation (e.g. TalonFX) for the rotor
     * @param motor The bare (unreduced) DCMotor model representing the entire motor group,
     *     including the leaders + all followers. For example, DCMotor.getKrakenX60Foc(numMotors)
     *     for numMotors -- this is the same numMotors provided as a separate parameter in this
     *     call. Gear reduction is applied separately, internal to this simulation, using the
     *     provided ratio.
     * @param rotorToMechanismRatio The ratio of the rotor to mechanism movement. This value should
     *     match what is provided in MotorIO implementation's config file. An error will be thrown
     *     if the MotorIO implementation reports a different ratio than what is provided here.
     * @param numMotors The number of motors (leader + all followers) utilized in this mechanism.
     *     This is the same value provided separately to the motor parameter. Additionally, this
     *     parameter should match what is provided in MotorIO implementation's config file. An error
     *     will be thrown if the MotorIO implementation reports a different number than what is
     *     provided here.
     * @param momentOfInertia The moment of inertia of the rotor in kg*m^2
     * @param useGravity Whether to simulate gravity effects (applies when orientation is vertical).
     *     Ignored when the mechanism is unbounded
     * @param characteristics RotaryMechCharacteristics object containing arm length, min/max
     *     angles, starting angle, and axis. Empty for an unbounded mechanism, which is simulated
     *     with no angle limits, no gravity and a starting angle of zero
     * @param absoluteEncoder Optional AbsoluteEncoderIOSim implementation for absolute encoder
     *     feedback
     * @param encoderName Name of the absolute encoder (used for logging)
     * @param friction Friction in the mechanism, in motor volts against mechanism velocity in
     *     rad/s
     */
    public RotaryActuatorSim(
            String name,
            MotorIOSim io,
            DCMotor motor,
            double rotorToMechanismRatio,
            int numMotors,
            MomentOfInertia momentOfInertia,
            Boolean useGravity,
            Optional<RotaryMechCharacteristics> characteristics,
            Optional<AbsoluteEncoderIOSim> absoluteEncoder,
            String encoderName,
            SimFriction friction) {
        super(name, characteristics, io, absoluteEncoder, encoderName);

        if (!Double.isFinite(rotorToMechanismRatio) || rotorToMechanismRatio <= 0.0) {
            throw new IllegalArgumentException("Rotor-to-mechanism ratio must be greater than zero and finite.");
        }

        if (numMotors < 1) {
            throw new IllegalArgumentException(
                    "Number of motors in the motor group must be greater than or equal to one.");
        }

        if (momentOfInertia.lte(KilogramSquareMeters.zero()))
            throw new IllegalArgumentException("momentOfInertia must be greater than zero!");

        this.rotorToMechanismRatio = rotorToMechanismRatio;
        this.numMotors = numMotors;
        this.friction = friction;

        // The same B term Models.singleJointedArmFromPhysicalConstants builds the sim's plant with
        accelerationPerVolt = rotorToMechanismRatio * motor.Kt / (motor.R * momentOfInertia.in(KilogramSquareMeters));
        gravityAccelerationAtHorizontal = characteristics
                .filter(c -> useGravity)
                .map(c ->
                        -1.5 * GRAVITY_METERS_PER_SECOND_SQUARED / c.armLength().in(Meters))
                .orElse(0.0);

        /*
         * Both the sim requires an unreduced DCMotor object with the proper number of motors to properly
         * model the gearbox; gearing is manually applied.
         */
        sim = characteristics
                .map(c -> new SingleJointedArmSim(
                        motor,
                        rotorToMechanismRatio,
                        momentOfInertia.in(KilogramSquareMeters),
                        c.armLength().in(Meters),
                        c.minAngle().in(Radians),
                        c.maxAngle().in(Radians),
                        useGravity,
                        c.startingAngle().in(Radians)))
                .orElseGet(() -> new SingleJointedArmSim(
                        motor,
                        rotorToMechanismRatio,
                        momentOfInertia.in(KilogramSquareMeters),
                        // Arm length only matters for gravity, which an unbounded mechanism lacks
                        1.0,
                        Double.NEGATIVE_INFINITY,
                        Double.POSITIVE_INFINITY,
                        false,
                        0.0));
    }

    @Override
    public void periodic() {
        Time currentTime = RobotController.getMeasureTime();
        double deltaTime = currentTime.minus(lastTime).in(Seconds);

        double batteryVolts = RobotController.getBatteryVoltage();
        friction.step(plant, Math.clamp(inputs.appliedVoltage.in(Volts), -batteryVolts, batteryVolts), deltaTime);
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

        AngularVelocity currentVelocity = RadiansPerSecond.of(sim.getVelocity());
        AngularAcceleration currentAcceleration;

        if (deltaTime > 0) {
            currentAcceleration = currentVelocity.minus(lastVelocity).div(Seconds.of(deltaTime));
        } else {
            currentAcceleration = RadiansPerSecondPerSecond.zero();
        }

        lastTime = currentTime;
        lastVelocity = currentVelocity;

        io.setMechanismPosition(Radians.of(sim.getAngle()));
        io.setMechanismVelocity(currentVelocity);
        io.setMechanismAcceleration(currentAcceleration);

        absoluteEncoder.ifPresent(encoderSim -> {
            encoderSim.setMechanismAngle(Radians.of(sim.getAngle()));
        });

        /*
         * Enforce consistency between the gear ratio and number of motors used to construct this mechanism's state-space model and that
         * reported by its corresponding MotorIO implementation; after the first mechanism.periodic() call below, the corresponding MotorIO
         * implementation's updateInputs() method will also be called, thereby correctly setting the motor parameters (e.g. rotorToMechanismRatio)
         * in the MotorIO.MotorIOInputs structure. Before then, these parameters will have their default values from the MotorIO interface (e.g.
         * rotorToMechanismRatio = 1.0, numMotors = 1).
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
        sim.setState(position.in(Radians), sim.getVelocity());
    }

    /** The arm sim as friction sees it, with gravity as its load. */
    private final class ArmPlant implements SimFriction.Plant {
        @Override
        public double velocity() {
            return sim.getVelocity();
        }

        @Override
        public double loadVolts() {
            return gravityAccelerationAtHorizontal * Math.cos(sim.getAngle()) / accelerationPerVolt;
        }

        @Override
        public void setInputVolts(double volts) {
            sim.setInput(volts);
        }

        @Override
        public void update(double dtSeconds) {
            sim.update(dtSeconds);
        }

        @Override
        public void stop() {
            sim.setState(sim.getAngle(), 0.0);
        }
    }
}
