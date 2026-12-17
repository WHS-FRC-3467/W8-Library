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

package frc.lib.statemachine;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

class GoalStateMachineTest {
    private enum Goal {
        STOP,
        RUN,
        DONE
    }

    /** A mechanism with no hardware. Each test gets a new one. */
    private static class TestMechanism implements Mechanism {}

    private final Scheduler scheduler = Scheduler.getDefault();
    private Mechanism mechanism;
    private GoalStateMachine<Goal> goals;

    /** Records every state entry, in order, so tests can check what the machine did. */
    private final List<Goal> entered = new ArrayList<>();

    private boolean runIsDone = false;

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize());
        setEnabled(true);

        mechanism = new TestMechanism();
        goals = new GoalStateMachine<>("Test", mechanism, Goal.class, Goal.STOP);
        goals.addState(Goal.STOP, c -> entered.add(Goal.STOP));
        goals.addState(Goal.RUN, c -> entered.add(Goal.RUN));
        goals.addState(Goal.DONE, c -> entered.add(Goal.DONE));
        goals.addTransition(Goal.RUN, Goal.DONE, () -> runIsDone);
        goals.start();
    }

    @AfterEach
    void tearDown() {
        scheduler.cancelAll();
        setEnabled(false);
    }

    private static void setEnabled(boolean enabled) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    private void runScheduler(int loops) {
        for (int i = 0; i < loops; i++) {
            scheduler.run();
        }
    }

    @Test
    void startsInInitialStateWhenEnabled() {
        assertFalse(goals.isRunning());

        runScheduler(1);

        assertTrue(goals.isRunning());
        assertEquals(Goal.STOP, goals.getActive());
        assertEquals(List.of(Goal.STOP), entered);
    }

    @Test
    void requestSwitchesState() {
        // Triggers read their value when the scheduler polls them, so make it before running.
        Trigger isRun = goals.is(Goal.RUN);
        runScheduler(1);
        assertFalse(isRun.getAsBoolean());

        goals.request(Goal.RUN);
        runScheduler(2);

        assertEquals(Goal.RUN, goals.getActive());
        assertEquals(List.of(Goal.STOP, Goal.RUN), entered);
        assertTrue(isRun.getAsBoolean());
    }

    @Test
    void stateHoldsWithoutRerunningItsBody() {
        runScheduler(10);

        assertEquals(List.of(Goal.STOP), entered);
    }

    @Test
    void requestingTheActiveStateDoesNothing() {
        runScheduler(1);

        goals.request(Goal.STOP);
        runScheduler(3);

        assertEquals(List.of(Goal.STOP), entered);
    }

    @Test
    void automaticTransitionFires() {
        runScheduler(1);
        goals.request(Goal.RUN);
        runScheduler(2);

        runIsDone = true;
        runScheduler(2);

        assertEquals(Goal.DONE, goals.getActive());
    }

    @Test
    void automaticTransitionFiresAgainWhenConditionStaysTrue() {
        // The condition never goes false between the two visits to RUN. A plain WPILib
        // StateMachine transition would not fire the second time.
        runIsDone = true;
        runScheduler(1);

        goals.request(Goal.RUN);
        runScheduler(3);
        assertEquals(Goal.DONE, goals.getActive());

        goals.request(Goal.STOP);
        runScheduler(3);
        assertEquals(Goal.STOP, goals.getActive());

        goals.request(Goal.RUN);
        runScheduler(3);
        assertEquals(Goal.DONE, goals.getActive());
        assertEquals(List.of(Goal.STOP, Goal.RUN, Goal.DONE, Goal.STOP, Goal.RUN, Goal.DONE), entered);
    }

    @Test
    void backToBackRequestsAreAllHandled() {
        runScheduler(1);

        goals.request(Goal.RUN);
        runScheduler(1);
        goals.request(Goal.STOP);
        runScheduler(1);
        goals.request(Goal.RUN);
        runScheduler(1);

        assertEquals(Goal.RUN, goals.getActive());
    }

    @Test
    void overrideCommandTakesMechanismThenMachineResumes() {
        Trigger isRun = goals.is(Goal.RUN);
        runScheduler(1);
        goals.request(Goal.RUN);
        runScheduler(2);
        assertTrue(isRun.getAsBoolean());

        Command override = mechanism.run(c -> c.park()).named("Override");
        scheduler.schedule(override);
        runScheduler(2);

        assertTrue(scheduler.isRunning(override));
        assertFalse(goals.isRunning());
        assertFalse(isRun.getAsBoolean());

        // A request made while the machine is not running is remembered.
        goals.request(Goal.DONE);
        scheduler.cancel(override);
        runScheduler(3);

        assertTrue(goals.isRunning());
        assertEquals(Goal.DONE, goals.getActive());
    }

    @Test
    void stopsWhenDisabledAndRestartsInInitialState() {
        runScheduler(1);
        goals.request(Goal.RUN);
        runScheduler(2);

        setEnabled(false);
        runScheduler(2);
        assertFalse(goals.isRunning());

        setEnabled(true);
        runScheduler(2);
        assertTrue(goals.isRunning());
        assertEquals(Goal.STOP, goals.getActive());
    }

    @Test
    void everyGoalNeedsAState() {
        GoalStateMachine<Goal> incomplete = new GoalStateMachine<>("Incomplete", mechanism, Goal.class, Goal.STOP);
        incomplete.addState(Goal.STOP, c -> {});

        assertThrows(IllegalStateException.class, incomplete::start);
    }

    /** Builds a second machine with hooks on RUN, since the shared one is already started. */
    private GoalStateMachine<Goal> hookedMachine(List<String> log) {
        GoalStateMachine<Goal> hooked = new GoalStateMachine<>("Hooked", new TestMechanism(), Goal.class, Goal.STOP);
        hooked.addState(Goal.STOP, c -> log.add("body STOP"));
        hooked.addState(Goal.RUN, c -> log.add("body RUN"));
        hooked.addState(Goal.DONE, c -> log.add("body DONE"));
        hooked.addTransition(Goal.RUN, Goal.DONE, () -> runIsDone);
        hooked.onEnter(Goal.RUN, () -> log.add("enter RUN"));
        hooked.onEnter(Goal.RUN, () -> log.add("enter RUN 2"));
        hooked.onExit(Goal.RUN, () -> log.add("exit RUN"));
        return hooked;
    }

    @Test
    void enterAndExitHooksRunOnRequests() {
        // Use the hooked machine instead of the shared one, which owns a different mechanism.
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        GoalStateMachine<Goal> hooked = hookedMachine(log);
        hooked.start();
        runScheduler(1);
        assertEquals(List.of("body STOP"), log);

        hooked.request(Goal.RUN);
        runScheduler(2);
        // Hooks run after the body is scheduled, in the order they were added.
        assertEquals(List.of("body STOP", "body RUN", "enter RUN", "enter RUN 2"), log);

        hooked.request(Goal.STOP);
        runScheduler(2);
        assertEquals(List.of("body STOP", "body RUN", "enter RUN", "enter RUN 2", "exit RUN", "body STOP"), log);
    }

    @Test
    void hooksRunOnAutomaticTransitions() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        GoalStateMachine<Goal> hooked = hookedMachine(log);
        hooked.start();
        runScheduler(1);
        hooked.request(Goal.RUN);
        runScheduler(2);

        runIsDone = true;
        runScheduler(2);

        assertEquals(Goal.DONE, hooked.getActive());
        assertTrue(log.indexOf("exit RUN") < log.indexOf("body DONE"));
    }

    @Test
    void hooksRunEveryTimeTheStateIsEntered() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        GoalStateMachine<Goal> hooked = hookedMachine(log);
        hooked.start();
        runScheduler(1);

        for (int i = 0; i < 2; i++) {
            hooked.request(Goal.RUN);
            runScheduler(2);
            hooked.request(Goal.STOP);
            runScheduler(2);
        }

        assertEquals(2, log.stream().filter("enter RUN"::equals).count());
        assertEquals(2, log.stream().filter("exit RUN"::equals).count());
    }

    @Test
    void hooksCannotBeAddedAfterStart() {
        assertThrows(IllegalStateException.class, () -> goals.onEnter(Goal.RUN, () -> {}));
        assertThrows(IllegalStateException.class, () -> goals.onExit(Goal.RUN, () -> {}));
    }
}
