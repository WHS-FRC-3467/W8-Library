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
import frc.robot.MatchRules.Mode;
import frc.robot.MatchRules.Period;
import java.util.HashSet;
import java.util.Optional;
import java.util.Random;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;

class MatchRulesTest {
    private final MatchRules rules = new MatchRules(new Random(1));
    private double clock = 100.0; // Doesn't start at zero, because it might not

    private void auto(double matchTime) {
        rules.update(Mode.AUTO, matchTime, clock);
    }

    private void teleop(double matchTime) {
        rules.update(Mode.TELEOP, matchTime, clock);
    }

    private void disabledFor(double seconds) {
        rules.update(Mode.DISABLED, -1.0, clock);
        clock += seconds;
        rules.update(Mode.DISABLED, -1.0, clock);
    }

    /** Plays auto, up to just before teleop. */
    private void playAuto(int redFuel, int blueFuel) {
        auto(20.0);
        rules.addFuel(RED, redFuel);
        rules.addFuel(BLUE, blueFuel);
        disabledFor(3.0);
    }

    private void assertHubs(double matchTime, Period period, HubStatus red, HubStatus blue) {
        teleop(matchTime);
        assertEquals(period, rules.getPeriod(), "period at " + matchTime);
        assertEquals(red, rules.getHubStatus(RED), "red hub at " + matchTime);
        assertEquals(blue, rules.getHubStatus(BLUE), "blue hub at " + matchTime);
    }

    /** Scores one fuel and returns what it was worth. */
    private int worth(Alliance hub) {
        int before = rules.getPoints(hub);
        rules.addFuel(hub, 1);
        return rules.getPoints(hub) - before;
    }

    @Test
    void hubsTakeTurnsWhenRedWinsAuto() {
        playAuto(5, 3);
        HubStatus on = HubStatus.ACTIVE;
        HubStatus grace = HubStatus.STILL_COUNTING;
        HubStatus off = HubStatus.INACTIVE;
        assertHubs(140.0, Period.TRANSITION, on, on);
        assertEquals(Optional.of(RED), rules.getFirstInactive());
        assertHubs(130.1, Period.TRANSITION, on, on);
        assertHubs(130.0, Period.SHIFT_1, grace, on);
        assertHubs(127.0, Period.SHIFT_1, grace, on);
        assertHubs(126.9, Period.SHIFT_1, off, on);
        assertHubs(105.1, Period.SHIFT_1, off, on);
        assertHubs(105.0, Period.SHIFT_2, on, grace);
        assertHubs(101.9, Period.SHIFT_2, on, off);
        assertHubs(80.0, Period.SHIFT_3, grace, on);
        assertHubs(76.9, Period.SHIFT_3, off, on);
        assertHubs(55.0, Period.SHIFT_4, on, grace);
        assertHubs(51.9, Period.SHIFT_4, on, off);
        assertHubs(30.0, Period.END_GAME, on, on);
        assertHubs(0.1, Period.END_GAME, on, on);
    }

    @Test
    void hubsTakeTurnsTheOtherWayWhenBlueWinsAuto() {
        playAuto(3, 5);
        assertHubs(120.0, Period.SHIFT_1, HubStatus.ACTIVE, HubStatus.INACTIVE);
        assertHubs(95.0, Period.SHIFT_2, HubStatus.INACTIVE, HubStatus.ACTIVE);
        assertHubs(70.0, Period.SHIFT_3, HubStatus.ACTIVE, HubStatus.INACTIVE);
        assertHubs(45.0, Period.SHIFT_4, HubStatus.INACTIVE, HubStatus.ACTIVE);
    }

    @Test
    void fuelIsOnlyWorthPointsWhenTheHubCounts() {
        playAuto(5, 3);
        assertEquals(5, rules.getPoints(RED));
        assertEquals(3, rules.getPoints(BLUE));
        teleop(135.0);
        assertEquals(1, worth(RED));
        assertEquals(1, worth(BLUE));
        teleop(128.0);
        assertEquals(1, worth(RED), "within 3 s");
        teleop(120.0);
        assertEquals(0, worth(RED));
        assertEquals(1, worth(BLUE));
        teleop(20.0);
        assertEquals(1, worth(RED));
        assertEquals(5 + 3, rules.getPoints(RED));
        assertEquals(3 + 2, rules.getPoints(BLUE));
        assertEquals(5, rules.getAutoFuel(RED), "teleop fuel isn't auto fuel");
    }

    @Test
    void fuelRightAfterAutoCountsForAuto() {
        playAuto(1, 1);
        assertEquals(Period.AFTER_AUTO, rules.getPeriod());
        assertEquals(1, worth(BLUE)); // Exactly 3 s after
        clock += 0.1;
        rules.update(Mode.DISABLED, -1.0, clock);
        assertEquals(0, worth(RED));
        teleop(140.0);
        assertEquals(Optional.of(BLUE), rules.getFirstInactive());
    }

    @Test
    void tiesAreRandom() {
        Set<Alliance> picks = new HashSet<>();
        for (int match = 0; match < 50; match++) {
            playAuto(2, 2);
            teleop(140.0);
            picks.add(rules.getFirstInactive().orElseThrow());
            disabledFor(5.0);
        }
        assertEquals(Set.of(RED, BLUE), picks);
    }

    @Test
    void theFieldCanOverruleWhoIsFirst() {
        playAuto(5, 3);
        rules.setFirstInactive(BLUE);
        assertTrue(rules.getFirstInactive().isEmpty(), "nothing is decided before teleop");
        teleop(140.0);
        rules.setFirstInactive(BLUE);
        assertHubs(120.0, Period.SHIFT_1, HubStatus.ACTIVE, HubStatus.INACTIVE);
    }

    @Test
    void fuelCountsForThreeSecondsAfterTheMatch() {
        playAuto(5, 3);
        teleop(0.1);
        teleop(-1.0); // Time ran out, but the robot is still enabled
        assertEquals(Period.AFTER_MATCH, rules.getPeriod());
        clock += 2.9;
        teleop(-1.0);
        assertEquals(1, worth(RED));
        clock += 0.2;
        teleop(-1.0);
        assertEquals(Period.AFTER_MATCH, rules.getPeriod());
        assertEquals(0, worth(RED));
        assertEquals(6, rules.getPoints(RED), "the score stays up");
    }

    @Test
    void stoppingEarlyDoesNotReactivateAHub() {
        playAuto(5, 3);
        teleop(120.0);
        disabledFor(1.0);
        assertEquals(0, worth(RED));
        assertEquals(1, worth(BLUE));
    }

    @Test
    void everythingCountsInPracticeWithoutAMatchClock() {
        assertEquals(Period.PRACTICE, rules.getPeriod());
        assertEquals(1, worth(RED), "before enabling");
        teleop(-1.0);
        assertEquals(Period.PRACTICE, rules.getPeriod());
        assertEquals(1, worth(RED));
        assertEquals(1, worth(BLUE));
        assertEquals(-1.0, rules.getSecondsLeft());
        assertEquals(-1.0, rules.getSecondsToNextShift());
    }

    @Test
    void eachMatchStartsFromZero() {
        rules.addFuel(RED, 9);
        playAuto(5, 3);
        assertEquals(5, rules.getPoints(RED), "practice fuel shouldn't count in the match");
        teleop(100.0);
        disabledFor(10.0);
        teleop(140.0); // Without an auto
        assertEquals(0, rules.getPoints(RED));
        assertEquals(0, rules.getAutoFuel(RED));
        disabledFor(10.0);
        teleop(-1.0);
        assertEquals(Period.PRACTICE, rules.getPeriod());
    }

    @Test
    void timersCountDown() {
        auto(12.5);
        assertEquals(12.5, rules.getSecondsLeft());
        teleop(134.0);
        assertEquals(134.0, rules.getSecondsLeft());
        assertEquals(4.0, rules.getSecondsToNextShift(), 1e-9);
        teleop(31.0);
        assertEquals(1.0, rules.getSecondsToNextShift(), 1e-9);
        teleop(29.0);
        assertEquals(-1.0, rules.getSecondsToNextShift());
    }
}
