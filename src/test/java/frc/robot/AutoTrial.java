/*
 * Copyright (C) 2025 Windham Windup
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

import frc.lib.physics.GamePieces;
import frc.lib.physics.PhysicsRecorder;
import frc.lib.physics.PhysicsWorld;
import java.io.PrintStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Properties;
import java.util.Random;
import java.util.Set;
import java.util.TreeMap;
import java.util.concurrent.TimeUnit;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.simulation.DriverStationSim;

/**
 * Runs one auto once, in the physics simulation, and writes down what happened. {@link AutoReport}
 * starts one of these per run, each in its own process, so that every run starts with robot code
 * that has just booted.
 */
final class AutoTrial {
    static final double AUTO_SECONDS = 20.0;
    /** A run that takes this long is probably stuck. {@link AutoRun} stops it after 120 s, so this must be shorter. */
    private static final int STUCK_SECONDS = 105;
    /** How long to keep simulating after auto, so that fuel in the air can land. */
    private static final double SETTLE_SECONDS = 3.0;

    private static final double LOOP_SECONDS = Constants.LOOP_PERIOD.in(org.wpilib.units.Units.Seconds);

    // ESTIMATES: how precisely students place the robot before a match, as standard deviations
    private static final double PLACEMENT_METERS = 0.02;
    private static final double PLACEMENT_DEGREES = 1.0;

    /** Touching the same thing again within this time is the same hit. */
    private static final double SAME_HIT_SECONDS = 0.5;

    private static final Set<String> OBSTACLES =
            Set.of("hub", "trench", "tower", "guardrail", "allianceWall", "otherRobot");

    private final PhysicsSim sim;
    private final PhysicsWorld world;
    private final GamePieces fuel;
    private final RobotContainer container;
    private final AutoHandler autoHandler;
    private final PrintStream path;

    private final Map<String, Double> lastTouched = new TreeMap<>();
    private final List<String> hits = new ArrayList<>();
    private double autoStart = Double.POSITIVE_INFINITY;
    private double speedBefore = 0.0;

    private double maxTiltDegrees = 0.0;
    private double maxPoseError = 0.0;
    private double distance = 0.0;
    private Pose2d last;

    private AutoTrial(PrintStream path) {
        this.path = path;
        sim = PhysicsSim.createIfRequested().orElseThrow();
        world = sim.getWorld();
        fuel = sim.getFuel();
        container = new RobotContainer();
        autoHandler = container.getAutoHandler();
        world.addStepListener(this::noticeHits);
        sim.startStepped(PhysicsSim.CLEAR_PLACE); // The auto moves it
    }

    /** Arguments: name of the auto, BLUE or RED, number of this run, folder for the results. */
    public static void main(String[] args) throws Exception {
        String auto = args[0];
        boolean blue = "BLUE".equals(args[1]);
        int run = Integer.parseInt(args[2]);
        Path folder = Path.of(args[3]);

        describeThreadsIfStuck();
        if (!HAL.initialize()) {
            throw new IllegalStateException("Could not start the simulated hardware");
        }
        PhysicsWorld.stopClock();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(blue ? AllianceStationID.BLUE_1 : AllianceStationID.RED_1);
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        DriverStationSim.notifyNewData();

        try (PrintStream path =
                new PrintStream(folder.resolve("run-" + run + ".csv").toFile())) {
            path.println("time,x,y,heading,estimatedX,estimatedY,held");
            Properties results = new AutoTrial(path).run(auto, blue ? "BlueHub" : "RedHub", run, folder);
            try (var out = Files.newBufferedWriter(folder.resolve("run-" + run + ".properties"))) {
                results.store(out, auto + " " + args[1]);
            }
        } catch (RuntimeException | Error e) {
            e.printStackTrace();
            System.exit(1); // Or it would wait forever, for the reason below
        }
        System.out.println(FINISHED);
        // Simulated devices leave threads running that would keep this process alive
        System.exit(0);
    }

    /** The last thing a run prints. If a stuck run printed this, it has its results, but the process didn't close. */
    static final String FINISHED = "The run is finished.";

    /** Prints what every thread is doing if the program still runs after a while, to find out why it got stuck. */
    private static void describeThreadsIfStuck() {
        Thread watcher = new Thread(
                () -> {
                    try {
                        TimeUnit.SECONDS.sleep(STUCK_SECONDS);
                    } catch (InterruptedException e) {
                        return;
                    }
                    System.out.println(
                            "\nStill running after " + STUCK_SECONDS + " s. This is what every thread is doing:");
                    Thread.getAllStackTraces().forEach((thread, calls) -> {
                        System.out.println("\n" + thread.getName() + " (" + thread.getState() + ")");
                        for (StackTraceElement call : calls) {
                            System.out.println("    " + call);
                        }
                    });
                },
                "StuckWatcher");
        watcher.setDaemon(true);
        watcher.start();
    }

    static List<String> autoNames() {
        HAL.initialize();
        return new RobotContainer().getAutoHandler().getAutoNames();
    }

    private Properties run(String auto, String hub, int run, Path folder) {
        // As before a match: disabled, with an auto selected
        autoHandler.select(auto);
        for (int i = 0; i < 25; i++) {
            autoHandler.prepare();
            loop();
        }

        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        autoHandler.startAuto();
        placeImperfectly(run);
        sim.setRandomSeed(run);
        sim.getFaults().choose(FaultChooser.requested()); // Breaks just as the auto starts
        // Only the first run, which can then be filmed. See physics/README.md
        PhysicsRecorder recorder = run == 1 ? new PhysicsRecorder(world, folder.resolve("run-1.physrec")) : null;
        last = world.getRobotPose().toPose2d();
        double start = world.getTime();
        autoStart = start;

        double finished = Double.NaN;
        int loops = (int) Math.round(AUTO_SECONDS / LOOP_SECONDS);
        for (int i = 0; i < loops; i++) {
            loop();
            measure(world.getTime() - start);
            if (Double.isNaN(finished) && !autoHandler.isAutoRunning()) {
                finished = world.getTime() - start;
            }
        }
        // The auto is over, whether it is done or not
        final Pose2d end = world.getRobotPose().toPose2d();
        final double endError = poseError();
        autoStart = Double.POSITIVE_INFINITY;
        autoHandler.cancelAuto();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        for (int i = 0; i < Math.round(SETTLE_SECONDS / LOOP_SECONDS); i++) {
            loop();
        }
        int scored = fuel.getScore(hub);
        int wrongHub = fuel.getScore("BlueHub") + fuel.getScore("RedHub") - scored;
        int held = fuel.getHeldCount();
        if (recorder != null) {
            recorder.close();
        }
        world.close();

        Properties results = new Properties();
        results.setProperty("scored", Integer.toString(scored));
        results.setProperty("wrongHub", Integer.toString(wrongHub));
        results.setProperty("held", Integer.toString(held));
        results.setProperty("finishedSeconds", format(finished));
        results.setProperty("distance", format(distance));
        results.setProperty("maxTiltDegrees", format(maxTiltDegrees));
        results.setProperty("maxPoseError", format(maxPoseError));
        results.setProperty("endPoseError", format(endError));
        results.setProperty("endX", format(end.getX()));
        results.setProperty("endY", format(end.getY()));
        results.setProperty("hopper", System.getProperty(PhysicsSim.HOPPER_PROPERTY, "simple"));
        results.setProperty("hits", String.join("; ", hits));
        return results;
    }

    /** Moves the robot slightly without telling the robot code, which thinks its placement was perfect. */
    private void placeImperfectly(int run) {
        if (run == 1) {
            return; // The first run shows what happens when everything goes right
        }
        Random random = new Random(run);
        random.nextGaussian(); // The first number hardly depends on the seed
        world.setRobotPose(world.getRobotPose()
                .toPose2d()
                .transformBy(new Transform2d(
                        PLACEMENT_METERS * random.nextGaussian(),
                        PLACEMENT_METERS * random.nextGaussian(),
                        Rotation2d.fromDegrees(PLACEMENT_DEGREES * random.nextGaussian()))));
    }

    /** What Robot does every loop. */
    private void loop() {
        Scheduler.getDefault().run();
        world.advance(LOOP_SECONDS);
    }

    private void measure(double time) {
        var pose = world.getRobotPose();
        Pose2d flat = pose.toPose2d();
        Pose2d estimated = estimatedPose();
        distance += flat.getTranslation().getDistance(last.getTranslation());
        last = flat;
        // How far the robot's own up direction is from straight up
        double up =
                new Translation3d(0.0, 0.0, 1.0).rotateBy(pose.getRotation()).getZ();
        maxTiltDegrees = Math.max(maxTiltDegrees, Math.toDegrees(Math.acos(Math.min(1.0, up))));
        maxPoseError = Math.max(maxPoseError, poseError());
        path.println(String.join(
                ",",
                format(time),
                format(flat.getX()),
                format(flat.getY()),
                format(flat.getRotation().getRadians()),
                format(estimated.getX()),
                format(estimated.getY()),
                Integer.toString(fuel.getHeldCount())));
    }

    private static Pose2d estimatedPose() {
        return GlobalPoseEstimator.getInstance().getEstimatedPose();
    }

    private double poseError() {
        return world.getRobotPose()
                .toPose2d()
                .getTranslation()
                .getDistance(estimatedPose().getTranslation());
    }

    /** Runs after every physics step, because a hit can be over before the next robot loop. */
    private void noticeHits() {
        double time = world.getTime();
        if (time < autoStart) {
            return;
        }
        for (String thing : world.getThingsTouchingRobot()) {
            if (!OBSTACLES.contains(thing)) {
                continue;
            }
            Double before = lastTouched.put(thing, time);
            if (before == null || time - before > SAME_HIT_SECONDS) {
                hits.add("%s at %.1f s (%.1f m/s)".formatted(thing, time - autoStart, speedBefore));
            }
        }
        speedBefore = world.getRobotVelocity().getNorm();
    }

    private static String format(double value) {
        return String.format(Locale.ROOT, "%.3f", value);
    }
}
