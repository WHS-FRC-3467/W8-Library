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

import frc.lib.physics.Battery;
import frc.lib.physics.Faults;
import frc.lib.physics.PhysicsWorld;
import frc.robot.subsystems.indexer.IndexerConstants;
import frc.robot.subsystems.intake.IntakeLinearConstants;
import frc.robot.subsystems.intake.IntakeRollerConstants;
import frc.robot.subsystems.shooter.FlywheelConstants;
import java.util.Arrays;
import java.util.Locale;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * Lets you break this robot in the physics simulation with the "Physics/Fault" chooser on the
 * dashboard, to see how the code copes. Nothing is broken at first.
 *
 * <p>{@code ./gradlew testAutos -Pphysics -Pfault=dead-drive} breaks it for a whole auto instead. To add
 * a fault, add a line to {@link Fault}.
 */
public final class FaultChooser {
    /** Name of the fault to test autos with. Gradle sets this system property for -Pfault. */
    static final String FAULT_PROPERTY = "physics.fault";

    private static final String DRIVE = "Drive/ModuleFrontLeft/Drive";
    private static final String STEER = "Drive/ModuleFrontLeft/Steer";

    // LOGS: in five matches, the roller stopped 10 times in 445 s although its motor pushed with 80 A. This is how long
    // each took. See "Fuel inside the robot" in physics/README.md
    private static final double JAMS_PER_MINUTE = 1.35;
    private static final double[] JAM_SECONDS = {0.22, 0.24, 0.30, 0.32, 0.32, 0.38, 0.54, 0.60, 0.62, 1.34};
    private static final double ROLLER_TURNING_RAD_PER_SEC = 30.0;

    /** What can break. How bad each fault is, is an ESTIMATE of something bad enough to matter in a match. */
    @SuppressWarnings("ImmutableEnumChecker") // The lambdas below never change
    enum Fault {
        NONE("None", faults -> {}),
        DEAD_DRIVE("Front left drive motor dead", faults -> faults.killMotor(DRIVE)),
        DEAD_STEER("Front left steer motor dead", faults -> faults.killMotor(STEER)),
        DEAD_FLYWHEEL("Flywheel motors dead", faults -> faults.killMotor(FlywheelConstants.NAME)),
        DEAD_INDEXER("Indexer motor dead", faults -> faults.killMotor(IndexerConstants.NAME)),
        STIFF_DRIVE("Front left wheel hard to turn", faults -> faults.addFriction(DRIVE, 5.0)),
        STIFF_INTAKE("Intake jammed", faults -> faults.addFriction(IntakeLinearConstants.NAME, 50.0)),
        INTAKE_JAMS(
                "Fuel jams the intake roller now and then",
                faults -> faults.jamSometimes(
                        IntakeRollerConstants.NAME, JAMS_PER_MINUTE, JAM_SECONDS, ROLLER_TURNING_RAD_PER_SEC)),
        SLIPPERY_WHEEL("Front left wheel has little grip", faults -> faults.loseGrip(DRIVE, 0.2)),
        // As empty as after a match, and with 1.6 times the resistance
        WEAK_BATTERY("Weak battery", faults -> faults.weakenBattery(7.0, 0.008)),
        GYRO_LOST("Gyro disconnected", Faults::disconnectGyro),
        GYRO_REBOOT("Gyro loses power for a second", faults -> faults.rebootGyro(1.0)),
        GYRO_DRIFT("Gyro drifts 1 degree per second", faults -> faults.driftGyro(Math.toRadians(1.0)));

        final String label;
        private final Consumer<Faults> cause;

        Fault(String label, Consumer<Faults> cause) {
            this.label = label;
            this.cause = cause;
        }

        /** Returns the name to use with -Pfault, such as "dead-drive". */
        String optionName() {
            return name().toLowerCase(Locale.ROOT).replace('_', '-');
        }
    }

    private final Faults faults;
    private final Selectable<Fault> chooser = new Selectable<>();
    private Fault lastSelected = Fault.NONE;
    private Fault current = Fault.NONE;

    /** Puts the chooser on the dashboard. */
    FaultChooser(PhysicsWorld world, Battery battery) {
        faults = new Faults(world, battery);
        for (Fault fault : Fault.values()) {
            if (fault == Fault.NONE) {
                chooser.addDefault(fault.label, fault);
            } else {
                chooser.add(fault.label, fault);
            }
        }
        Tunables.publish("Physics/Fault", chooser);
    }

    /** Returns the fault that was asked for with -Pfault. */
    static Fault requested() {
        String name = System.getProperty(FAULT_PROPERTY, Fault.NONE.optionName());
        return Arrays.stream(Fault.values())
                .filter(fault -> fault.optionName().equals(name))
                .findFirst()
                .orElseThrow(() -> new IllegalArgumentException("There is no fault named " + name + ". There are: "
                        + Arrays.stream(Fault.values()).map(Fault::optionName).toList()));
    }

    /** Changes when random faults happen. The same seed gives the same times. */
    void setRandomSeed(long seed) {
        faults.setRandomSeed(seed);
    }

    /** Obeys the dashboard, and logs. Call once per robot loop. */
    void periodic() {
        Fault selected = chooser.getSelected();
        // Only when it changes, to leave a fault that was chosen from Java alone
        if (selected != null && selected != lastSelected) {
            lastSelected = selected;
            choose(selected);
        }
        Logger.recordOutput("Physics/Fault", current.label);
    }

    /** Repairs what was broken before, and breaks something else. */
    void choose(Fault fault) {
        faults.clear();
        fault.cause.accept(faults);
        current = fault;
    }
}
