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

package frc.lib.physics;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.TreeSet;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.Supplier;
import java.util.stream.IntStream;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.MathShared;
import org.wpilib.math.util.MathSharedStore;
import org.wpilib.simulation.SystemcoreSim;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

/**
 * A full 3D physics simulation of the robot and field, running underneath unmodified robot code.
 *
 * <p>The robot and field are described in MuJoCo model (XML) files, not in Java. Motors are matched
 * up <b>by name</b>: when a {@link frc.lib.io.motor.MotorIOTalonFXSim} is created with the name
 * "Hood" and the model has a {@code <motor name="Hood">}, the two are connected. From then on
 *
 * <ul>
 *   <li>the simulated TalonFX's torque pushes on the 3D model, and
 *   <li>the 3D model's motion is what the TalonFX's sensors read.
 * </ul>
 *
 * A motor that is not in the model keeps using its ordinary WPILib mechanism simulation, so a model
 * can be built up one mechanism at a time.
 *
 * <p>Physics runs on its own thread at the model's timestep, because the motor controllers' own
 * control loops are much faster than the 20 ms robot loop. All public methods are safe to call from
 * any thread.
 */
public final class PhysicsWorld implements AutoCloseable {
    /** The robot's end of a connection to a motor in the model. */
    public interface MotorPort {
        /**
         * Torque the motor(s) currently apply to the mechanism, after the gearbox.
         *
         * @return torque in newton-meters; positive drives the mechanism in its positive direction
         */
        double getMechanismTorqueNewtonMeters();

        /**
         * Tells the motor's sensors how the mechanism is moving.
         *
         * @param positionRad mechanism position in radians
         * @param velocityRadPerSec mechanism velocity in radians per second
         * @param accelerationRadPerSecSq mechanism acceleration in radians per second squared
         */
        void setMechanismState(double positionRad, double velocityRadPerSec, double accelerationRadPerSecSq);

        /** Returns what the motor(s) together draw from the battery; negative if they charge it. */
        default double getSupplyCurrentAmps() {
            return 0.0;
        }

        /**
         * Tells the motor what the battery gives it. Never called if the world has no {@link Battery}.
         *
         * @param volts battery voltage
         * @param enabled false while a brownout turns motors off
         */
        default void setPower(double volts, boolean enabled) {}
    }

    /** Name that the robot's base must have in the model. */
    public static final String ROBOT_BODY = "robot";

    // If the computer can't keep up, skip time rather than falling ever further behind
    private static final double MAX_CATCH_UP_SECONDS = 0.1;

    // Enough to wake a body that is asleep. Must be more than sleep_tolerance in the model
    private static final double WAKE_METERS_PER_SECOND = 0.03;

    private static volatile PhysicsWorld active = null;

    private static volatile long stoppedClock = 0L; // Nanoseconds. See stopClock

    private static final class Motor {
        final String name;
        final int actuator;
        MotorPort port = null;
        double lastVelocity = 0.0;
        double lastTorque = 0.0; // Newton-meters, from the motor alone
        // Extra torque to apply during the next step only, e.g. a ball dragging on a flywheel
        double extraTorque = 0.0;
        boolean dead = false; // Makes no torque and uses no power. See Faults

        Motor(String name, int actuator) {
            this.name = name;
            this.actuator = actuator;
        }
    }

    // Fair, so that the robot loop always gets its turn between physics steps
    private final ReentrantLock lock = new ReentrantLock(true);
    private final MuJoCo mujoco;
    private final Path model;
    private final double timestep;
    private final Map<String, Motor> motors = new HashMap<>();
    private final Map<String, Integer> freeJoints = new HashMap<>();
    private final Map<String, Integer> bodies = new HashMap<>();
    private final Map<String, Integer> sensors = new HashMap<>();
    private final List<Runnable> stepListeners = new ArrayList<>();
    private final int robotJoint;
    private Supplier<List<String>> cargo = List::of;

    private Battery battery = null; // Null if motors always get the voltage they ask for
    private Notifier notifier = null;
    private double lastWallTime = 0.0;
    private double unsimulatedTime = 0.0;
    private double skippedTime = 0.0;
    // Total rotation from setRobotPose, which gyros must not notice
    private Rotation2d placedYaw = Rotation2d.ZERO;

    /** The robot's main gyro. */
    @Getter
    private final SimulatedGyro gyro = new SimulatedGyro(this);

    /** The gyro that the robot uses if the main one doesn't answer. */
    @Getter
    private final SimulatedGyro backupGyro = new SimulatedGyro(this);

    /**
     * Loads a model. Nothing moves until {@link #start} or {@link #step} is called.
     *
     * @param library path of the MuJoCo library (mujoco.dll, libmujoco.so or libmujoco.dylib)
     * @param model path of the MJCF (XML) model
     */
    public PhysicsWorld(Path library, Path model) {
        this.model = model;
        mujoco = new MuJoCo(library, model);
        // The timestep is set in the model file; one step shows us what it is
        mujoco.step();
        timestep = mujoco.time();
        mujoco.reset();
        robotJoint = freeJoint(ROBOT_BODY);
    }

    /** Returns the world that motors connect to, if physics is being simulated. */
    public static Optional<PhysicsWorld> active() {
        return Optional.ofNullable(active);
    }

    /**
     * Makes this the world that motors created from now on connect to. Call before constructing any
     * subsystem.
     */
    public void activate() {
        active = this;
    }

    /** Starts simulating in real time on a background thread. */
    public void start() {
        lastWallTime = Timer.getMonotonicTimestamp();
        notifier = new Notifier(this::catchUp);
        notifier.setName("PhysicsWorld");
        notifier.startPeriodic(timestep);
    }

    /**
     * Runs however many steps are needed to reach the present.
     *
     * <p>Uses the monotonic clock because AdvantageKit makes the usual one stand still during each
     * robot loop, which would make physics run in 20 ms bursts.
     */
    private void catchUp() {
        double now = Timer.getMonotonicTimestamp();
        unsimulatedTime += now - lastWallTime;
        lastWallTime = now;
        if (unsimulatedTime > MAX_CATCH_UP_SECONDS) {
            double skipped = unsimulatedTime - MAX_CATCH_UP_SECONDS;
            locked(() -> skippedTime += skipped);
            unsimulatedTime = MAX_CATCH_UP_SECONDS;
        }
        while (unsimulatedTime >= timestep) {
            step();
            unsimulatedTime -= timestep;
        }
    }

    /**
     * Makes WPILib's clock stand still, except in {@link #advance}. Call it right after starting the
     * simulated hardware, before creating anything that looks at the clock.
     *
     * <p>The clock always starts at 1 s. If it started at a different time in each run, then "have 0.3 s
     * passed?" would sometimes be rounded differently, and no two runs would be the same.
     */
    public static void stopClock() {
        stoppedClock = 1_000_000_000L;
        RobotController.setTimeSource(() -> stoppedClock);
        // WPILib's math classes, such as Debouncer, use the computer's clock unless a real robot program says otherwise
        MathSharedStore.setMathShared(new MathShared() {
            @Override
            public void reportError(String error, StackTraceElement[] stackTrace) {
                DriverStationErrors.reportError(error, stackTrace);
            }

            @Override
            public double getTimestamp() {
                return Timer.getTimestamp();
            }
        });
    }

    /** Undoes {@link #stopClock}. */
    public static void restartClock() {
        RobotController.setTimeSource(RobotController::getMonotonicTime);
    }

    /**
     * Simulates some time as fast as the computer can, for tests and for running many autos. Use it instead
     * of {@link #start}, after {@link #stopClock}. It moves WPILib's clock along, so robot code
     * can't tell the difference.
     *
     * @param seconds how much time to simulate, normally one robot loop
     */
    public void advance(double seconds) {
        for (int i = 0; i < Math.round(seconds / timestep); i++) {
            step();
            stoppedClock += Math.round(timestep * 1e9);
        }
    }

    /** Advances the simulation by one timestep. */
    public void step() {
        lock.lock();
        try {
            for (Motor motor : motors.values()) {
                double torque = motor.port == null || motor.dead ? 0.0 : motor.port.getMechanismTorqueNewtonMeters();
                motor.lastTorque = torque;
                mujoco.setControl(motor.actuator, torque + motor.extraTorque);
                motor.extraTorque = 0.0;
            }
            mujoco.step();
            for (Motor motor : motors.values()) {
                publishState(motor);
            }
            updateBattery();
            stepListeners.forEach(Runnable::run);
        } finally {
            lock.unlock();
        }
    }

    private void updateBattery() {
        if (battery == null) {
            return;
        }
        double amps = 0.0;
        for (Motor motor : motors.values()) {
            amps += motor.port == null || motor.dead ? 0.0 : motor.port.getSupplyCurrentAmps();
        }
        battery.update(amps, timestep);
        SystemcoreSim.setVInVoltage(battery.getVoltage());
        for (Motor motor : motors.values()) {
            if (motor.port != null) {
                motor.port.setPower(battery.getVoltage(), battery.areMotorsEnabled());
            }
        }
    }

    /**
     * Powers all connected motors from a battery, and makes its voltage the one that robot code sees.
     *
     * @param battery the battery
     */
    public void setBattery(Battery battery) {
        runLocked(() -> this.battery = battery);
    }

    private void publishState(Motor motor) {
        double velocity = mujoco.actuatorVelocity(motor.actuator);
        if (motor.port != null) {
            motor.port.setMechanismState(
                    mujoco.actuatorPosition(motor.actuator), velocity, (velocity - motor.lastVelocity) / timestep);
        }
        motor.lastVelocity = velocity;
    }

    /**
     * Connects a motor to the {@code <motor>} of the same name in the model.
     *
     * @param name the motor's name
     * @param port the motor
     * @return false if the model has no motor with that name
     */
    public boolean connectMotor(String name, MotorPort port) {
        lock.lock();
        try {
            Optional<Motor> motor = findMotor(name);
            motor.ifPresent(m -> {
                m.port = port;
                publishState(m);
            });
            return motor.isPresent();
        } finally {
            lock.unlock();
        }
    }

    /** Disconnects a motor, after which it applies no torque. */
    public void disconnectMotor(String name) {
        lock.lock();
        try {
            findMotor(name).ifPresent(m -> m.port = null);
        } finally {
            lock.unlock();
        }
    }

    private Optional<Motor> findMotor(String name) {
        Motor known = motors.get(name);
        if (known == null) {
            int id = mujoco.id(MuJoCo.ACTUATOR, name);
            if (id >= 0) {
                known = new Motor(name, id);
                motors.put(name, known);
            }
        }
        return Optional.ofNullable(known);
    }

    private Motor motor(String name) {
        return findMotor(name).orElseThrow(() -> new IllegalArgumentException("No <motor> named " + name));
    }

    /** Returns how far a mechanism has moved, in radians, by the name of its motor. */
    public double getMotorPosition(String name) {
        return locked(() -> mujoco.actuatorPosition(motor(name).actuator));
    }

    /** Returns the speed of a mechanism in radians per second, by the name of its motor. */
    public double getMotorVelocity(String name) {
        return locked(() -> mujoco.actuatorVelocity(motor(name).actuator));
    }

    /** Returns the torque that a motor applies to its mechanism in newton-meters, by the motor's name. */
    public double getMotorTorque(String name) {
        return locked(() -> motor(name).lastTorque);
    }

    /**
     * Returns the reading of a sensor in the model that measures one number.
     *
     * @param name the sensor's name in the model
     * @return its reading; a {@code <touch>} sensor gives newtons
     */
    public double getSensor(String name) {
        return locked(() -> mujoco.sensorValue(sensors.computeIfAbsent(name, n -> requireId(MuJoCo.SENSOR, n))));
    }

    /**
     * Gives a mechanism a sudden kick, such as a game piece slowing down a flywheel.
     *
     * @param name name of the mechanism's motor
     * @param newtonMeterSeconds angular impulse; negative slows a mechanism that is spinning forward
     */
    public void applyMotorImpulse(String name, double newtonMeterSeconds) {
        lock.lock();
        try {
            motor(name).extraTorque += newtonMeterSeconds / timestep;
        } finally {
            lock.unlock();
        }
    }

    /**
     * Registers something to run after every physics step, on the physics thread. Keep it quick.
     *
     * @param listener what to run
     */
    public void addStepListener(Runnable listener) {
        lock.lock();
        try {
            stepListeners.add(listener);
        } finally {
            lock.unlock();
        }
    }

    /** Returns the path of the model file that this world was loaded from. */
    public Path getModel() {
        return model;
    }

    /**
     * Splits the work of each step over more threads. That only helps if many things touch each other in separate
     * groups, such as a robot and several piles of game pieces: each group is worked out by one thread. It doesn't
     * change the results.
     *
     * @param count how many threads to use besides the one that calls {@link #step}
     */
    public void setExtraThreads(int count) {
        runLocked(() -> mujoco.setExtraThreads(count));
    }

    /** Returns the length of one physics step in seconds. */
    public double getTimestep() {
        return timestep;
    }

    /** Returns simulated seconds since the world was loaded. */
    public double getTime() {
        return locked(mujoco::time);
    }

    /** Returns the names of all bodies with a {@code <freejoint>} whose name starts like this. */
    public List<String> findFreeBodies(String prefix) {
        return locked(() -> IntStream.range(0, mujoco.jointCount())
                .filter(mujoco::isFreeJoint)
                .mapToObj(joint -> mujoco.name(MuJoCo.JOINT, joint))
                .filter(name -> name.startsWith(prefix))
                .toList());
    }

    /**
     * Returns where a body is on the field.
     *
     * @param name the body's name in the model
     * @return its pose, in the WPILib field coordinate system
     */
    public Pose3d getBodyPose(String name) {
        return locked(() -> {
            int body = bodies.computeIfAbsent(name, n -> requireId(MuJoCo.BODY, n));
            return new Pose3d(
                    new Translation3d(
                            mujoco.bodyPosition(body, 0), mujoco.bodyPosition(body, 1), mujoco.bodyPosition(body, 2)),
                    new Rotation3d(new Quaternion(
                            mujoco.bodyQuaternion(body, 0),
                            mujoco.bodyQuaternion(body, 1),
                            mujoco.bodyQuaternion(body, 2),
                            mujoco.bodyQuaternion(body, 3))));
        });
    }

    /** Returns where the robot really is, as opposed to where odometry thinks it is. */
    public Pose3d getRobotPose() {
        return getBodyPose(ROBOT_BODY);
    }

    /** Returns the robot's real velocity in the field frame, in meters per second. */
    public Translation3d getRobotVelocity() {
        return getFreeBodyVelocity(ROBOT_BODY);
    }

    /** Returns the robot's real rotation rates about its own x, y and z axes, in radians per second. */
    public Translation3d getRobotAngularVelocity() {
        return locked(() -> velocityAt(mujoco.velocityIndex(robotJoint) + 3));
    }

    /**
     * Picks the robot up and puts it down, stationary, somewhere else on the floor. Its gyro doesn't
     * notice, so reset the pose estimator to the same pose.
     *
     * @param pose the new pose
     */
    public void setRobotPose(Pose2d pose) {
        // Slightly above the floor, so that it is never placed intersecting it
        double height = 0.01;
        runLocked(() -> {
            placedYaw = placedYaw.plus(
                    pose.getRotation().minus(getRobotPose().toPose2d().getRotation()));
            Pose3d from = getRobotPose();
            Pose3d to =
                    new Pose3d(new Translation3d(pose.getX(), pose.getY(), height), new Rotation3d(pose.getRotation()));
            for (String body : cargo.get()) {
                Pose3d inRobot = getBodyPose(body).relativeTo(from);
                Pose3d moved = to.transformBy(new Transform3d(Pose3d.ZERO, inRobot));
                if (isSlidingBody(body)) {
                    setSlidingBody(body, moved.getTranslation(), Translation3d.ZERO);
                } else {
                    setFreeBody(body, moved, Translation3d.ZERO);
                }
            }
            setFreeBody(ROBOT_BODY, to, Translation3d.ZERO);
            mujoco.forward(); // So that getRobotPose() is right immediately
        });
    }

    /**
     * Sets what {@link #setRobotPose} must move along with the robot, because it is loose inside it.
     *
     * @param cargo returns the names of the bodies, each of which must have a {@code <freejoint>} or be a
     *     sliding body
     */
    void setCargo(Supplier<List<String>> cargo) {
        runLocked(() -> this.cargo = cargo);
    }

    /**
     * Changes what a body collides with. Two things collide if either one's type matches the other's
     * affinity. The model file explains what each bit stands for.
     *
     * @param name the body's name; it must have exactly one geom
     * @param type bit mask, like contype in the model
     * @param affinity bit mask, like conaffinity in the model. Use only bits that it had in the model
     */
    void setCollisions(String name, int type, int affinity) {
        runLocked(() -> mujoco.setCollisions(requireId(MuJoCo.BODY, name), type, affinity));
    }

    /** Returns the mass of a body in kilograms, without what is attached to it by joints. */
    public double getBodyMass(String name) {
        return locked(() -> mujoco.mass(requireId(MuJoCo.BODY, name)));
    }

    /** Returns how far the robot has turned by itself, not counting {@link #setRobotPose}. */
    Rotation2d getTurnedYaw() {
        return locked(() -> getRobotPose().toPose2d().getRotation().minus(placedYaw));
    }

    /** Makes a motor stop producing torque and using power, or work again. */
    void setMotorDead(String name, boolean dead) {
        runLocked(() -> motor(name).dead = dead);
    }

    /** Returns the torque (or force) in newton-meters (or newtons) that friction in a motor's joint takes. */
    double getMotorFriction(String name) {
        return locked(() -> mujoco.jointFriction(motor(name).actuator));
    }

    void setMotorFriction(String name, double friction) {
        runLocked(() -> mujoco.setJointFriction(motor(name).actuator, friction));
    }

    /** Returns the coefficient of friction of the wheel that a motor turns. */
    double getWheelGrip(String name) {
        return locked(() -> mujoco.grip(motor(name).actuator));
    }

    void setWheelGrip(String name, double coefficient) {
        runLocked(() -> mujoco.setGrip(motor(name).actuator, coefficient));
    }

    /** Returns the linear velocity in the field frame of a body that has a {@code <freejoint>}. */
    public Translation3d getFreeBodyVelocity(String name) {
        return locked(() -> velocityAt(mujoco.velocityIndex(freeJoint(name))));
    }

    /**
     * Moves a body that has a {@code <freejoint>}.
     *
     * @param name name of the body's free joint, which must be the same as the body's
     * @param pose its new pose on the field
     * @param velocity its new linear velocity in the field frame, in meters per second. It won't be
     *     spinning.
     */
    public void setFreeBody(String name, Pose3d pose, Translation3d velocity) {
        locked(() -> {
            int joint = freeJoint(name);
            int position = mujoco.positionIndex(joint);
            Quaternion rotation = pose.getRotation().getQuaternion();
            double[] values = {
                pose.getX(),
                pose.getY(),
                pose.getZ(),
                rotation.getW(),
                rotation.getX(),
                rotation.getY(),
                rotation.getZ()
            };
            for (int i = 0; i < values.length; i++) {
                mujoco.setPosition(position + i, values[i]);
            }
            int speed = mujoco.velocityIndex(joint);
            double[] speeds = {velocity.getX(), velocity.getY(), velocity.getZ(), 0.0, 0.0, 0.0};
            if (velocity.getNorm() < WAKE_METERS_PER_SECOND) {
                // A body that has stopped moving is asleep, and stays where it is put, even in midair,
                // unless it has some speed
                speeds[2] = -WAKE_METERS_PER_SECOND;
            }
            for (int i = 0; i < speeds.length; i++) {
                mujoco.setVelocity(speed + i, speeds[i]);
            }
            return null;
        });
    }

    /**
     * Returns the names of all sliding bodies whose name starts like this. They can go anywhere but never turn,
     * because instead of a {@code <freejoint>} they have three sliding joints: along the field's x, y and z axes,
     * in that order, the first with the same name as the body.
     */
    List<String> findSlidingBodies(String prefix) {
        return locked(() -> IntStream.range(0, mujoco.jointCount())
                .filter(joint -> !mujoco.isFreeJoint(joint))
                .mapToObj(joint -> mujoco.name(MuJoCo.JOINT, joint))
                .filter(name -> name.startsWith(prefix) && mujoco.id(MuJoCo.BODY, name) >= 0)
                .toList());
    }

    private boolean isSlidingBody(String name) {
        return !mujoco.isFreeJoint(requireId(MuJoCo.JOINT, name));
    }

    /** Moves a sliding body, like {@link #setFreeBody}. See {@link #findSlidingBodies}. */
    void setSlidingBody(String name, Translation3d position, Translation3d velocity) {
        runLocked(() -> {
            int joint = requireId(MuJoCo.JOINT, name);
            int body = requireId(MuJoCo.BODY, name);
            double[] to = {position.getX(), position.getY(), position.getZ()};
            double[] speeds = {velocity.getX(), velocity.getY(), velocity.getZ()};
            if (velocity.getNorm() < WAKE_METERS_PER_SECOND) {
                speeds[2] = -WAKE_METERS_PER_SECOND; // Or it might stay asleep, as in setFreeBody
            }
            for (int axis = 0; axis < 3; axis++) {
                // Joint positions count from where the body is in the model file
                mujoco.setPosition(mujoco.positionIndex(joint) + axis, to[axis] - mujoco.modelPosition(body, axis));
                mujoco.setVelocity(mujoco.velocityIndex(joint) + axis, speeds[axis]);
            }
        });
    }

    /** Returns the velocity in the field frame of a sliding body. */
    Translation3d getSlidingBodyVelocity(String name) {
        return locked(() -> velocityAt(mujoco.velocityIndex(requireId(MuJoCo.JOINT, name))));
    }

    /** Returns where a sliding body is in the model file, which is a good place for it while it isn't needed. */
    Translation3d getModelPosition(String name) {
        return locked(() -> {
            int body = requireId(MuJoCo.BODY, name);
            return new Translation3d(
                    mujoco.modelPosition(body, 0), mujoco.modelPosition(body, 1), mujoco.modelPosition(body, 2));
        });
    }

    /** Makes poses right immediately after {@link #setFreeBody}, instead of after the next step. */
    void updatePoses() {
        runLocked(mujoco::forward);
    }

    /** Makes MuJoCo simulate a body again if it had stopped because the body wasn't moving. */
    void wake(String freeBody) {
        runLocked(() -> {
            int speed = mujoco.velocityIndex(freeJoint(freeBody));
            if (mujoco.velocity(speed) == 0.0) {
                mujoco.setVelocity(speed, 1e-3); // Any movement will do. This is 1 mm/s
            }
        });
    }

    /** Returns a copy of every joint position in the model, e.g. to replay the motion later. */
    public double[] getJointPositions() {
        return locked(mujoco::positions);
    }

    /** Makes the robot heavier by the mass of another body, because it is now carrying it. */
    void addToRobotMass(String carriedBody) {
        runLocked(() ->
                mujoco.addMass(requireId(MuJoCo.BODY, ROBOT_BODY), mujoco.mass(requireId(MuJoCo.BODY, carriedBody))));
    }

    /** Undoes {@link #addToRobotMass}. */
    void removeFromRobotMass(String carriedBody) {
        runLocked(() ->
                mujoco.addMass(requireId(MuJoCo.BODY, ROBOT_BODY), -mujoco.mass(requireId(MuJoCo.BODY, carriedBody))));
    }

    /**
     * Returns what the robot is touching: the name of the shape in the model, or of the body it is part
     * of if the shape has no name. Names end before the first "_", which starts a copy's number.
     */
    public Set<String> getThingsTouchingRobot() {
        return locked(() -> {
            int robot = requireId(MuJoCo.BODY, ROBOT_BODY);
            Set<String> names = new TreeSet<>();
            for (int contact = 0; contact < mujoco.contactCount(); contact++) {
                for (int side = 0; side < 2; side++) {
                    int other = mujoco.contactGeom(contact, 1 - side);
                    if (mujoco.outermostBody(mujoco.contactGeom(contact, side)) != robot
                            || mujoco.outermostBody(other) == robot) {
                        continue;
                    }
                    String name = mujoco.name(MuJoCo.GEOM, other);
                    if (name.isEmpty()) {
                        name = mujoco.name(MuJoCo.BODY, mujoco.outermostBody(other));
                    }
                    names.add(name.split("_", 2)[0]);
                }
            }
            return names;
        });
    }

    /**
     * Returns whether a point on the robot, such as a camera, has a clear view of a point on the field. The
     * field, game pieces and other robots can be in the way. The robot's own parts are ignored.
     *
     * @param target the point to look at, slightly in front of any surface it is on
     * @param onRobot the point on the robot
     */
    public boolean canSee(Translation3d target, Translation3d onRobot) {
        return locked(() -> {
            // From the target, because the first thing it hits is then the robot unless something is in the way
            int geom = mujoco.firstGeomBetween(
                    new double[] {target.getX(), target.getY(), target.getZ()},
                    new double[] {onRobot.getX(), onRobot.getY(), onRobot.getZ()});
            return geom < 0 || mujoco.outermostBody(geom) == requireId(MuJoCo.BODY, ROBOT_BODY);
        });
    }

    /** Returns simulated time that was left out because the computer couldn't keep up, in seconds. */
    public double getSkippedSeconds() {
        return locked(() -> skippedTime);
    }

    /** Logs the true state of the world. Call once per robot loop, from the robot thread. */
    public void log() {
        Logger.recordOutput("Physics/RobotPose", getRobotPose());
        if (battery != null) {
            Logger.recordOutput("Physics/Battery/Voltage", battery.getVoltage());
            Logger.recordOutput("Physics/Battery/UsedAmpHours", battery.getUsedAmpHours());
            Logger.recordOutput("Physics/Battery/BrownedOut", battery.isBrownedOut());
        }
        Logger.recordOutput("Physics/SkippedSeconds", getSkippedSeconds());
        Logger.recordOutput("Physics/Contacts", (int) locked(mujoco::contactCount));
    }

    /** Stops the simulation and frees its memory. The world can't be used afterwards. */
    @Override
    public void close() {
        if (notifier != null) {
            notifier.close();
        }
        lock.lock();
        try {
            if (active == this) {
                active = null;
            }
            mujoco.close();
        } finally {
            lock.unlock();
        }
    }

    private int freeJoint(String name) {
        return freeJoints.computeIfAbsent(name, n -> {
            int joint = requireId(MuJoCo.JOINT, n);
            if (!mujoco.isFreeJoint(joint)) {
                throw new IllegalArgumentException("Joint " + n + " is not a <freejoint>");
            }
            return joint;
        });
    }

    private int requireId(int type, String name) {
        int id = mujoco.id(type, name);
        if (id < 0) {
            throw new IllegalArgumentException("The physics model has nothing named " + name);
        }
        return id;
    }

    private Translation3d velocityAt(int index) {
        return new Translation3d(mujoco.velocity(index), mujoco.velocity(index + 1), mujoco.velocity(index + 2));
    }

    /** Runs something while the world holds still. */
    void runLocked(Runnable action) {
        locked(() -> {
            action.run();
            return null;
        });
    }

    /** Works something out while the world holds still. */
    <T> T locked(Supplier<T> action) {
        lock.lock();
        try {
            return action.get();
        } finally {
            lock.unlock();
        }
    }
}
