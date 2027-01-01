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

package frc.robot;

import static org.wpilib.units.Units.Meters;

import frc.lib.physics.Battery;
import frc.lib.physics.GamePieces;
import frc.lib.physics.GamePieces.Box;
import frc.lib.physics.GamePieces.Launch;
import frc.lib.physics.Hopper;
import frc.lib.physics.Hopper.Collisions;
import frc.lib.physics.PhysicsRecorder;
import frc.lib.physics.PhysicsWorld;
import frc.robot.subsystems.indexer.IndexerConstants;
import frc.robot.subsystems.intake.IntakeLinearConstants;
import frc.robot.subsystems.intake.IntakeRollerConstants;
import frc.robot.subsystems.shooter.FlywheelConstants;
import frc.robot.subsystems.shooter.HoodConstants;
import frc.robot.subsystems.tower.TowerConstants;
import java.nio.file.Path;
import java.util.List;
import java.util.Optional;
import java.util.Random;
import lombok.Getter;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * What {@link PhysicsWorld} can't know by itself: how this robot picks up and shoots this season's
 * game pieces, and where they score. The shapes and masses are in the {@code physics} folder.
 *
 * <p>It only looks at how the simulated mechanisms move, never at commands or subsystems. The robot
 * code doesn't know that this class exists.
 *
 * <p>Run the simulation with {@code ./gradlew run -Pphysics} to use it. See
 * physics/README.md.
 */
public final class PhysicsSim implements AutoCloseable {
    /** Path of the MuJoCo library. Gradle sets this system property for -Pphysics; otherwise physics is off. */
    public static final String LIBRARY_PROPERTY = "physics.library";

    /**
     * How the robot holds fuel. Gradle sets this system property for -PphysicsHopper=real or simple.
     *
     * <ul>
     *   <li>real: fuel stays in the simulation, rolls around in the hopper and is moved by the rollers
     *   <li>simple: fuel disappears when it touches the intake, and reappears at the shooter at a fixed
     *       rate. This takes less time to simulate.
     * </ul>
     */
    public static final String HOPPER_PROPERTY = "physics.hopper";

    /** Whether to simulate the cameras. Gradle sets this system property to true for -PphysicsVision. */
    public static final String VISION_PROPERTY = "physics.vision";

    /** File to record the simulation to. Gradle sets this system property for -Precord. */
    private static final String RECORDING_PROPERTY = "physics.recording";

    /** A place without fuel or field parts, in front of red's wall. The middle of the field, (0, 0), is full of fuel. */
    public static final Pose2d CLEAR_PLACE = new Pose2d(-5.76, -2.42, Rotation2d.ZERO);

    private static final Path MODEL = Path.of("physics", "world-2026.xml");

    // The same, and what is needed to simulate fuel inside the robot
    private static final Path MODEL_WITH_REAL_HOPPER = Path.of("physics", "world-2026-hopper.xml");

    // Fuel
    private static final double FUEL_RADIUS = 0.075;
    private static final double FUEL_MASS = 0.215;
    private static final int HOPPER_CAPACITY = 50; // Only for the simple hopper; the real one is full when it's full
    private static final int PRELOAD = 8;

    // Collision groups, explained in world-2026.xml
    private static final int FIELD = 1;
    private static final int ROBOT = 2;
    private static final int FUEL = 8;
    private static final int ROBOT_INSIDE = 16;

    // Where the center of held fuel can be, in the robot's frame. MEASURED from the robot's CAD
    private static final double HOPPER_BACK_X = -0.341; // With the intake in; it slides back with the intake
    private static final double HOPPER_FRONT_X = 0.30;
    private static final double HOPPER_HALF_WIDTH = 0.34;
    private static final double HOPPER_BOTTOM_Z = 0.15;
    private static final double HOPPER_TOP_Z = 0.60;

    private static final int REAL_HOPPER_EXTRA_THREADS = 2;

    // Fuel in front of the bumper's inside edge, or on top of other fuel, doesn't roll in or out over the bumper
    private static final double PACKED_BACK_X = -0.35;
    private static final double PACKED_BOTTOM_Z = 0.35;

    // Intake, in the robot's frame. It slides out of the back of the robot, slightly downward.
    private static final double INTAKE_STOWED_X = -0.314;
    private static final double INTAKE_SLOPE = Math.toRadians(8.3);
    private static final double INTAKE_HALF_WIDTH = 0.296;
    private static final double INTAKE_REACH = 0.12; // How far behind the roller fuel gets grabbed
    private static final double INTAKE_MIN_EXTENSION = 0.23;
    private static final double ROLLING = 2.0 * Math.PI; // rad/s; slower than this is stopped
    private static final double EJECT_SPEED = 1.5;

    // Shooter, in the robot's frame. Fuel is squeezed between the flywheel and the hood, and leaves
    // along the hood's tangent.
    private static final double FLYWHEEL_X = 0.28;
    private static final double FLYWHEEL_Z = 0.47;
    private static final double FLYWHEEL_RADIUS = 0.0516;
    private static final double FUEL_TO_FLYWHEEL = 0.1165; // Between their centers, squeezed
    private static final double LAUNCH_ANGLE_AT_ZERO_HOOD = Math.toRadians(75.0);
    private static final double LANE_OFFSET = 0.0914; // Fuel is shot in two lanes, side by side
    // Fuel speed / flywheel surface speed. Fitted to shots in matches by assuming that most scored
    private static final double SPEED_TRANSFER = 0.765;
    // Average while shooting in matches, from the energy the flywheel used. ESTIMATE, because how much energy each fuel
    // takes is calculated, not measured. physics/MEASURING.md has a test
    private static final double FUEL_PER_SECOND = 17.0;
    // ESTIMATES: how much shots vary, as standard deviations
    private static final double SPEED_SPREAD = 0.015;
    private static final double ANGLE_SPREAD = Math.toRadians(0.7);

    // Battery, fitted to logs of three matches, and checked against two others. A match used about 7 Ah. The real one
    // was
    // weaker (12.5 V, 0.017 ohm, 0.3 V/Ah), but then the simulated voltage drops too far: see physics/MEASURING.md
    private static final double BATTERY_VOLTS = 12.2;
    private static final double BATTERY_OHMS = 0.013;
    private static final double BATTERY_VOLTS_PER_AMP_HOUR = 0.2;
    private static final double BATTERY_MAX_USED_AMP_HOURS = 7.5; // Emptier than this was never measured

    // Hub
    private static final double HUB_X = 3.6475; // From the middle of the field
    private static final double HUB_HALF_OPENING = 0.53;
    private static final double HUB_FLOOR_Z = 1.435;
    private static final double HUB_CATCH_HEIGHT = 0.17;
    private static final double HUB_DELAY_SECONDS = 1.5; // ESTIMATE

    @Getter
    private final PhysicsWorld world;

    @Getter
    private final GamePieces fuel;

    @Getter
    private final Battery battery =
            new Battery(BATTERY_VOLTS, BATTERY_OHMS, BATTERY_VOLTS_PER_AMP_HOUR, BATTERY_MAX_USED_AMP_HOURS);

    @Getter
    private final OtherRobots otherRobots;

    @Getter
    private final MatchSim match;

    @Getter
    private final FaultChooser faults;

    private final Random random = new Random(3467); // Fixed seed, so runs can be repeated
    private final Optional<Hopper> hopper;
    private Optional<PhysicsVision> vision = Optional.empty();
    private double nextShotTime = 0.0;
    private double nextEjectTime = 0.0;
    private double lane = LANE_OFFSET;

    /**
     * Turns physics on, if it was asked for. Call before creating any subsystems, because motors
     * look for the physics world when they are created.
     *
     * @return the simulation, or empty to simulate mechanisms separately as usual
     */
    public static Optional<PhysicsSim> createIfRequested() {
        return Optional.ofNullable(System.getProperty(LIBRARY_PROPERTY))
                .filter(library -> !library.isBlank())
                .map(library -> new PhysicsSim(Path.of(library), isHopperReal() ? MODEL_WITH_REAL_HOPPER : MODEL));
    }

    private static boolean isHopperReal() {
        return System.getProperty(HOPPER_PROPERTY, "simple").equals("real");
    }

    /**
     * Loads the field and robot, and makes motors that are created from now on part of them.
     *
     * @param library path of the MuJoCo library
     * @param model path of the model
     */
    public PhysicsSim(Path library, Path model) {
        world = new PhysicsWorld(library, model);
        // Moving fuel depends on these, so if the model lacks one, fail now with a clear message
        for (String motor : List.of(
                IntakeLinearConstants.NAME,
                IntakeRollerConstants.NAME,
                IndexerConstants.NAME,
                TowerConstants.NAME,
                FlywheelConstants.NAME,
                HoodConstants.NAME)) {
            world.getMotorPosition(motor);
        }
        fuel = new GamePieces(world, "fuel", FUEL_RADIUS, HOPPER_CAPACITY);
        if (!isHopperReal()) {
            hopper = Optional.empty();
            fuel.setCollisions(new Collisions(FUEL, FIELD | ROBOT | FUEL));
            fuel.addIntake(this::intakeZone, this::isIntaking);
        } else {
            world.setExtraThreads(REAL_HOPPER_EXTRA_THREADS);
            hopper = Optional.of(new Hopper(
                    world,
                    fuel,
                    this::hopperSpace,
                    this::packedSpace,
                    this::preloadSpace,
                    new Collisions(FUEL, FIELD | ROBOT | FUEL | ROBOT_INSIDE),
                    new Collisions(0, FIELD)));
        }
        addHub("Red", -HUB_X, 1.0);
        addHub("Blue", HUB_X, -1.0);
        match = new MatchSim(
                alliance -> fuel.getScore(alliance == Alliance.RED ? "RedHub" : "BlueHub"), world::getTime);
        world.addStepListener(this::moveFuel);
        otherRobots = new OtherRobots(world);
        world.setBattery(battery);
        faults = new FaultChooser(world, battery);
        world.activate();
        // After activating, because this uses the intake's constants. They pick the real robot's gains only if
        // physics is active when they are first used
        fuel.preload(PRELOAD);
    }

    /**
     * Starts simulating in real time.
     *
     * @param pose where the robot code thinks the robot is
     */
    public void start(Pose2d pose) {
        prepare(pose);
        world.start();
    }

    /**
     * Starts simulating, but time only passes in {@link PhysicsWorld#advance}. Needs
     * {@link PhysicsWorld#stopClock} first. Runs as fast as the computer can, and
     * gives the same result every time.
     *
     * @param pose where the robot code thinks the robot is
     */
    public void startStepped(Pose2d pose) {
        prepare(pose);
    }

    private void prepare(Pose2d pose) {
        world.setRobotPose(pose);
        if (Boolean.getBoolean(VISION_PROPERTY)) {
            vision = Optional.of(PhysicsVision.create(world));
        }
        // Never closed, because the simulator just gets stopped. At most the last second is lost
        Optional.ofNullable(System.getProperty(RECORDING_PROPERTY))
                .ifPresent(file -> new PhysicsRecorder(world, Path.of(file)));
    }

    /** Returns the simulated cameras, or empty without -PphysicsVision. */
    Optional<PhysicsVision> getVision() {
        return vision;
    }

    /** Changes everything random: how shots scatter, camera noise and jams. The same seed gives the same result. */
    public void setRandomSeed(long seed) {
        random.setSeed(seed);
        faults.setRandomSeed(seed);
        vision.ifPresent(cameras -> cameras.setRandomSeed(seed));
    }

    /** Logs the simulation. Call once per robot loop. */
    public void log() {
        world.log();
        fuel.log();
        match.update();
        otherRobots.periodic();
        faults.periodic();
    }

    private void addHub(String alliance, double x, double towardMiddle) {
        fuel.addGoal(
                alliance + "Hub",
                new Box(
                        new Translation3d(x - HUB_HALF_OPENING, -HUB_HALF_OPENING, HUB_FLOOR_Z),
                        new Translation3d(x + HUB_HALF_OPENING, HUB_HALF_OPENING, HUB_FLOOR_Z + HUB_CATCH_HEIGHT)),
                // It comes back out toward the middle of the field. Height and speed are ESTIMATES
                new Launch(
                        new Translation3d(x + towardMiddle * 0.75, 0.0, 0.6),
                        new Translation3d(towardMiddle * 1.5, 0.0, 0.0)),
                HUB_DELAY_SECONDS);
    }

    private double intakeExtension() {
        return world.getMotorPosition(IntakeLinearConstants.NAME) * IntakeLinearConstants.DRUM_RADIUS.in(Meters);
    }

    private boolean isIntaking() {
        return intakeExtension() > INTAKE_MIN_EXTENSION && world.getMotorVelocity(IntakeRollerConstants.NAME) > ROLLING;
    }

    private Box intakeZone() {
        double rollerX = INTAKE_STOWED_X - intakeExtension() * Math.cos(INTAKE_SLOPE);
        return new Box(
                new Translation3d(rollerX - INTAKE_REACH, -INTAKE_HALF_WIDTH, 0.0),
                new Translation3d(rollerX + INTAKE_REACH, INTAKE_HALF_WIDTH, 0.25));
    }

    /** Shoots and ejects fuel. Runs after each physics step. */
    private void moveFuel() {
        double time = world.getTime();
        double indexerSpeed = world.getMotorVelocity(IndexerConstants.NAME);
        double towerSpeed = world.getMotorVelocity(TowerConstants.NAME);
        double flywheelSpeed = world.getMotorVelocity(FlywheelConstants.NAME);

        if (hopper.isPresent()) {
            // The rollers move the fuel. All that's left is to launch it when it touches the flywheel
            if (flywheelSpeed > ROLLING) {
                int launched = hopper.get().launch(PhysicsSim::touchesFlywheel, position -> {
                    lane = position.getY();
                    return shot(flywheelSpeed);
                });
                slowFlywheel(launched, flywheelSpeed);
            }
            return;
        }

        if (indexerSpeed > ROLLING && towerSpeed > ROLLING && flywheelSpeed > ROLLING) {
            if (time >= nextShotTime && fuel.launch(shot(flywheelSpeed))) {
                nextShotTime = time + 1.0 / FUEL_PER_SECOND;
                slowFlywheel(1, flywheelSpeed);
            }
        }

        boolean ejecting = intakeExtension() > INTAKE_MIN_EXTENSION
                && indexerSpeed < -ROLLING
                && world.getMotorVelocity(IntakeRollerConstants.NAME) < -ROLLING;
        if (ejecting && time >= nextEjectTime) {
            nextEjectTime = time + 1.0 / FUEL_PER_SECOND;
            Box zone = intakeZone();
            double y = random.nextDouble(-1.0, 1.0) * (INTAKE_HALF_WIDTH - FUEL_RADIUS);
            fuel.launch(new Launch(
                    new Translation3d(zone.min().getX() - FUEL_RADIUS, y, 0.15),
                    new Translation3d(-EJECT_SPEED, 0.0, 0.0)));
        }
    }

    /** Takes the energy of launched fuel out of the flywheel. */
    private void slowFlywheel(int launched, double flywheelSpeed) {
        // About half of the energy that the flywheel gives up is lost to slipping, so it
        // loses twice the kinetic energy of the fuel: 2 (1/2 m v^2) = impulse x speed
        double fuelSpeed = flywheelSpeed * FLYWHEEL_RADIUS * SPEED_TRANSFER;
        world.applyMotorImpulse(FlywheelConstants.NAME, -launched * FUEL_MASS * fuelSpeed * fuelSpeed / flywheelSpeed);
    }

    private static boolean touchesFlywheel(Translation3d fuelPosition) {
        return Math.hypot(fuelPosition.getX() - FLYWHEEL_X, fuelPosition.getZ() - FLYWHEEL_Z)
                < FLYWHEEL_RADIUS + FUEL_RADIUS;
    }

    /** Where the center of fuel is when the robot is holding it. */
    private List<Box> hopperSpace() {
        double back = HOPPER_BACK_X - intakeExtension() * Math.cos(INTAKE_SLOPE);
        return List.of(new Box(
                new Translation3d(back, -HOPPER_HALF_WIDTH, HOPPER_BOTTOM_Z),
                new Translation3d(HOPPER_FRONT_X, HOPPER_HALF_WIDTH, HOPPER_TOP_Z)));
    }

    /** The part of {@link #hopperSpace} where fuel is packed and doesn't need to roll. */
    private List<Box> packedSpace() {
        Box hopper = hopperSpace().get(0);
        return List.of(
                new Box(
                        new Translation3d(
                                PACKED_BACK_X, hopper.min().getY(), hopper.min().getZ()),
                        hopper.max()),
                new Box(new Translation3d(hopper.min().getX(), hopper.min().getY(), PACKED_BOTTOM_Z), hopper.max()));
    }

    /** Where there is room for the center of preloaded fuel: low down before the tower, then above the rollers. */
    private List<Box> preloadSpace() {
        double back = HOPPER_BACK_X - intakeExtension() * Math.cos(INTAKE_SLOPE) + FUEL_RADIUS;
        return List.of(
                new Box(new Translation3d(-0.045, -0.229, 0.28), new Translation3d(-0.02, 0.229, 0.28)),
                new Box(new Translation3d(back, -0.229, 0.31), new Translation3d(-0.045, 0.229, 0.465)));
    }

    /** Works out where and how fast the next fuel leaves the shooter. */
    private Launch shot(double flywheelSpeed) {
        double hood = world.getMotorPosition(HoodConstants.NAME);
        double angle = LAUNCH_ANGLE_AT_ZERO_HOOD - hood;
        // At the end of the hood, the line from the flywheel to the fuel is square to the shot
        Translation3d position = new Translation3d(
                FLYWHEEL_X - FUEL_TO_FLYWHEEL * Math.sin(angle), lane, FLYWHEEL_Z + FUEL_TO_FLYWHEEL * Math.cos(angle));
        lane = -lane;

        double speed = flywheelSpeed * FLYWHEEL_RADIUS * SPEED_TRANSFER * (1.0 + SPEED_SPREAD * random.nextGaussian());
        double pitch = angle + ANGLE_SPREAD * random.nextGaussian();
        double yaw = ANGLE_SPREAD * random.nextGaussian();
        return new Launch(
                position,
                new Translation3d(
                        speed * Math.cos(pitch) * Math.cos(yaw),
                        speed * Math.cos(pitch) * Math.sin(yaw),
                        speed * Math.sin(pitch)));
    }

    @Override
    public void close() {
        vision.ifPresent(PhysicsVision::close);
        world.close();
    }
}
