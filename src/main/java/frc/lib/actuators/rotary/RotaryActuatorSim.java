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
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;

/**
 * A simulated implementation of the RotaryActuator base class that uses SingleJointedArmSim to
 * simulate the behavior of a rotary mechanism.
 *
 * @param <ConfigType> the type which holds the MotorIO implementation's config
 */
public class RotaryActuatorSim<ConfigType> extends RotaryActuator<ConfigType> {

    /**
     * Contains the data needed to elect to simulate gravity in {@link RotaryActuatorSim}
     *
     * @param armLength The length of the simulated arm from the pivot point
     */
    public record Gravity(Distance armLength) {
        // For syntactic sugar
        public static Optional<Gravity> none() {
            return Optional.empty();
        }

        public static Optional<Gravity> of(Distance armLength) {
            return Optional.of(new Gravity(armLength));
        }
    }

    /**
     * Contains the data needed to elect to use hard limits in a a {@link RotaryActuatorSim}
     *
     * @param minAngle The lowest angle the
     */
    public record HardLimits(Angle minAngle, Angle maxAngle) {
        // For syntactic sugar
        public static Optional<HardLimits> none() {
            return Optional.empty();
        }

        public static Optional<HardLimits> of(Angle minAngle, Angle maxAngle) {
            return Optional.of(new HardLimits(minAngle, maxAngle));
        }
    }

    // Must be the same object as {@code super.io}
    private final MotorIOSim<ConfigType> simMotorIO;
    // Must be the same object as {@code super.absoluteEncoder}
    private final Optional<AbsoluteEncoderIOSim> simEncoderIO;

    private final SingleJointedArmSim sim;

    private Time lastTime = RobotController.getMeasureTime();
    private AngularVelocity lastVelocity = RadiansPerSecond.zero();
    private final double rotorToMechanismRatio;
    private final int numMotors;

    /**
     * Constructs a simulated rotary mechanism with the given parameters.
     *
     * @param name Name of the rotary mechanism
     * @param io MotorIOSim implementation (e.g. TalonFX) for the rotor
     * @param motorGroup The bare (unreduced) DCMotor model representing the entire motor group,
     *     including the leaders + all followers. For example, DCMotor.getKrakenX60Foc(numMotors)
     *     for numMotors -- this is the same numMotors provided as a separate parameter in this
     *     call. Gear reduction is applied separately, internal to this object, using the
     *     provided ratio.
     * @param rotorToMechanismRatio The ratio of the rotor to mechanism movement. This value should
     *     match what is provided in MotorIO implementation's config object. An error will be thrown
     *     if the MotorIO implementation reports a different ratio than what is provided here.
     * @param numMotors The number of motors (leader + all followers) utilized in this mechanism.
     *     This is the same value provided separately to the motor parameter. Additionally, this
     *     parameter should match what is provided in the MotorIO implementation's config object.
     *     An error will be thrown if the MotorIO implementation reports a different number than what
     *     is provided here.
     * @param momentOfInertia The moment of inertia of the rotor in kg*m^2
     * @param useGravity Whether to simulate gravity effects (applies when orientation is vertical)
     * @param characteristics RotaryMechCharacteristics object containing arm length, min/max
     *     angles, starting angle, and axis
     * @param absoluteEncoder Optional simulated absolute encoder and its log name, for absolute
     *     encoder feedback
     */
    public RotaryActuatorSim(
            String name,
            MotorIOSim<ConfigType> io,
            DCMotor motorGroup,
            double rotorToMechanismRatio,
            int numMotors,
            MomentOfInertia momentOfInertia,
            Optional<Gravity> gravity,
            Optional<HardLimits> hardLimits,
            Optional<EncoderData<AbsoluteEncoderIOSim>> absoluteEncoder) {
        super(name, io, absoluteEncoder);

        if (!Double.isFinite(rotorToMechanismRatio) || rotorToMechanismRatio <= 0.0) {
            throw new IllegalArgumentException("Rotor-to-mechanism ratio must be greater than zero and finite.");
        }

        if (numMotors < 1) {
            throw new IllegalArgumentException(
                    "Number of motors in the motor group must be greater than or equal to one.");
        }

        if (momentOfInertia.lte(KilogramSquareMeters.zero()))
            throw new IllegalArgumentException("momentOfInertia must be greater than zero!");

        this.simMotorIO = io;
        this.simEncoderIO = absoluteEncoder.map(EncoderData::io);

        this.rotorToMechanismRatio = rotorToMechanismRatio;
        this.numMotors = numMotors;

        /*
         * Both the sim requires an unreduced DCMotor object with the proper number of motors to properly
         * model the gearbox; gearing is manually applied.
         */
        sim = new SingleJointedArmSim(
                motorGroup,
                rotorToMechanismRatio,
                momentOfInertia.in(KilogramSquareMeters),
                gravity.map(g -> g.armLength().in(Meters))
                        .orElse(1.0), // 1.0 as a stand-in, this value is unused if gravity is disabled
                hardLimits
                        .map(l -> l.minAngle().in(Radians))
                        .orElse(Double.NEGATIVE_INFINITY), // Unreachable value, literally designates no limit
                hardLimits
                        .map(l -> l.maxAngle().in(Radians))
                        .orElse(Double.POSITIVE_INFINITY), // Unreachable value, literally designates no limit
                gravity.isPresent(),
                hardLimits
                        .map(l -> l.minAngle().in(Radians))
                        .orElse(0.0) // Start at low limit if it exists, otherwise 0.0
                );
    }

    @Override
    public void periodic() {
        Time currentTime = RobotController.getMeasureTime();
        double deltaTime = currentTime.minus(lastTime).in(Seconds);

        sim.setInputVoltage(inputs.appliedVoltage.in(Volts));
        sim.update(deltaTime);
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

        simMotorIO.setMechanismPosition(Radians.of(sim.getAngle()));
        simMotorIO.setMechanismVelocity(currentVelocity);
        simMotorIO.setMechanismAcceleration(currentAcceleration);

        simEncoderIO.ifPresent(encoderSim -> {
            encoderSim.setMechanismAngle(Radians.of(sim.getAngle()));
        });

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
        sim.setState(position.in(Radians), sim.getVelocity());
    }
}
