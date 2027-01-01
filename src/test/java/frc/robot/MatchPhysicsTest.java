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

import static frc.robot.SimulatedRobot.x;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.physics.GamePieces.Launch;
import frc.robot.MatchRules.Period;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfSystemProperty;
import org.wpilib.driverstation.Alliance;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.simulation.DriverStationSim;

/**
 * Drops real (simulated) fuel into hubs during a match.
 *
 * <p>Only runs with -Pphysics, which provides the MuJoCo library.
 */
@EnabledIfSystemProperty(named = PhysicsSim.LIBRARY_PROPERTY, matches = ".+")
class MatchPhysicsTest {
    private static final double BLUE_HUB_X = 3.6475;
    private static final int FUEL = 3;

    private PhysicsSim sim;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        sim = PhysicsSim.createIfRequested().orElseThrow();
        sim.getFuel().preload(2 * 2 * FUEL);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setGameData("B"); // Blue is inactive in shift 1
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
    }

    @AfterEach
    void tearDown() {
        DriverStationSim.setGameData("");
        DriverStationSim.setMatchTime(-1.0);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        sim.close();
    }

    /** Runs a second of the match, or more, without waiting for real time to pass. */
    private void run(double fromMatchTime, double seconds) {
        double start = sim.getWorld().getTime();
        for (double t = 0.0; t < seconds; t = sim.getWorld().getTime() - start) {
            DriverStationSim.setMatchTime(fromMatchTime - t);
            DriverStationSim.notifyNewData();
            for (int i = 0; i < Math.round(0.02 / sim.getWorld().getTimestep()); i++) {
                sim.getWorld().step();
            }
            sim.log();
        }
    }

    /** Drops fuel into both hubs, from above. */
    private void dropFuel(double fromMatchTime) {
        sim.getWorld().setRobotPose(new Pose2d(x(2.0), 0.0, Rotation2d.ZERO));
        for (int i = 0; i < FUEL; i++) {
            for (double hubX : new double[] {BLUE_HUB_X, -BLUE_HUB_X}) {
                assertTrue(sim.getFuel()
                        .launch(new Launch(new Translation3d(hubX - x(2.0), 0.2 * (i - 1), 2.2), Translation3d.ZERO)));
            }
        }
        run(fromMatchTime, 1.0);
    }

    private void assertPoints(int blue, int red) {
        assertEquals(blue, sim.getMatch().getRules().getPoints(Alliance.BLUE), "blue points");
        assertEquals(red, sim.getMatch().getRules().getPoints(Alliance.RED), "red points");
    }

    @Test
    void fuelGoesThroughAnInactiveHubWithoutScoring() {
        dropFuel(120.0);
        assertEquals(Period.SHIFT_1, sim.getMatch().getRules().getPeriod());
        assertEquals(FUEL, sim.getFuel().getScore("BlueHub"), "it still goes in");
        assertEquals(FUEL, sim.getFuel().getScore("RedHub"));
        assertPoints(0, FUEL);

        int onField = sim.getFuel().getFieldPositions().length;
        run(119.0, 1.5);
        assertEquals(onField + 2 * FUEL, sim.getFuel().getFieldPositions().length, "and comes back out");

        dropFuel(95.0);
        assertEquals(Period.SHIFT_2, sim.getMatch().getRules().getPeriod());
        assertEquals(2 * FUEL, sim.getFuel().getScore("BlueHub"));
        assertEquals(2 * FUEL, sim.getFuel().getScore("RedHub"));
        assertPoints(FUEL, FUEL);
    }
}
