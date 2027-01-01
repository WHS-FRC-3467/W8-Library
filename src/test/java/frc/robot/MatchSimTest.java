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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.driverstation.Alliance.BLUE;
import static org.wpilib.driverstation.Alliance.RED;

import frc.robot.MatchRules.HubStatus;
import frc.robot.MatchRules.Period;
import java.util.EnumMap;
import java.util.Map;
import java.util.Optional;
import java.util.Random;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

/** Checks that matches follow the simulated driver station, and what robot code gets told. */
class MatchSimTest {
    private final Map<Alliance, Integer> fuel = new EnumMap<>(Map.of(RED, 0, BLUE, 0));
    private double clock = 0.0;
    private MatchSim match;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        resetDriverStation();
        match = new MatchSim(fuel::get, () -> clock, new Random(1));
    }

    @AfterEach
    void resetDriverStation() {
        DriverStationSim.setGameData("");
        DriverStationSim.setRobotMode(RobotMode.UNKNOWN);
        driverStation(false, -1.0);
    }

    private static void driverStation(boolean enabled, double matchTime) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.setMatchTime(matchTime);
        DriverStationSim.notifyNewData();
    }

    /** Runs two robot loops, because robot code sees new game data one loop late. */
    private void loop() {
        for (int i = 0; i < 2; i++) {
            clock += 0.02;
            match.update();
            DriverStationSim.notifyNewData();
        }
    }

    private void auto(int redFuel, int blueFuel) {
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
        driverStation(true, 20.0);
        loop();
        fuel.merge(RED, redFuel, Integer::sum);
        fuel.merge(BLUE, blueFuel, Integer::sum);
        loop();
        disable();
    }

    private void disable() {
        driverStation(false, -1.0); // The simulator's window sets the time to -1 too
        loop();
    }

    private void teleop(double matchTime) {
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        driverStation(true, matchTime);
        loop();
    }

    private static void type(String gameData) {
        DriverStationSim.setGameData(gameData);
        DriverStationSim.notifyNewData();
    }

    @Test
    void theRobotIsToldWhoWonAutoWhenTeleopStarts() {
        auto(3, 5);
        assertEquals(Optional.empty(), MatchState.getGameData());
        teleop(140.0);
        assertEquals(Optional.of("B"), MatchState.getGameData());
        teleop(120.0);
        assertEquals(Period.SHIFT_1, match.getRules().getPeriod());
        assertEquals(HubStatus.INACTIVE, match.getRules().getHubStatus(BLUE));
        fuel.merge(RED, 2, Integer::sum);
        fuel.merge(BLUE, 2, Integer::sum);
        loop();
        assertEquals(5, match.getRules().getPoints(RED));
        assertEquals(5, match.getRules().getPoints(BLUE));

        disable();
        auto(5, 3);
        assertEquals(Optional.empty(), MatchState.getGameData(), "left over from the last match");
        teleop(140.0);
        assertEquals(Optional.of("R"), MatchState.getGameData());
    }

    @Test
    void robotAndHubsAgreeInMatchesWithoutAuto() {
        for (int i = 0; i < 20; i++) {
            teleop(140.0);
            Alliance first = match.getRules().getFirstInactive().orElseThrow();
            assertEquals(Optional.of(first == RED ? "R" : "B"), MatchState.getGameData());
            disable();
        }
    }

    @Test
    void typedGameDataIsUsedAndKept() {
        type("R");
        auto(3, 5);
        teleop(140.0);
        assertEquals(Optional.of(RED), match.getRules().getFirstInactive());
        disable();
        auto(3, 5);
        assertEquals(Optional.of("R"), MatchState.getGameData());
        teleop(120.0);
        assertEquals(HubStatus.INACTIVE, match.getRules().getHubStatus(RED));

        type("nonsense"); // To test what robot code does with it
        disable();
        auto(3, 5);
        teleop(140.0);
        assertEquals(Optional.of("nonsense"), MatchState.getGameData());
        assertEquals(Optional.of(BLUE), match.getRules().getFirstInactive());
    }

    @Test
    void gameDataCanBeTypedDuringTeleop() {
        auto(3, 5);
        teleop(140.0);
        for (String typed : new String[] {"R", "B", "R"}) {
            type(typed);
            loop();
            assertEquals(Optional.of(typed), MatchState.getGameData());
            assertEquals(
                    typed.equals("R") ? RED : BLUE,
                    match.getRules().getFirstInactive().orElseThrow());
        }
    }

    @Test
    void enablingWithoutAMatchClockIsPractice() {
        teleop(-1.0);
        fuel.merge(RED, 4, Integer::sum);
        loop();
        assertEquals(Period.PRACTICE, match.getRules().getPeriod());
        assertEquals(4, match.getRules().getPoints(RED));
        assertEquals(Optional.empty(), MatchState.getGameData());
    }
}
