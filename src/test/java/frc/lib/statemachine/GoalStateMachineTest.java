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
        goals.addState(Goal.STOP, () -> entered.add(Goal.STOP));
        goals.addState(Goal.RUN, () -> entered.add(Goal.RUN));
        goals.addState(Goal.DONE, () -> entered.add(Goal.DONE));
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
        incomplete.addState(Goal.STOP, () -> {});

        assertThrows(IllegalStateException.class, incomplete::start);
    }

    /** Builds a second machine with hooks on RUN, since the shared one is already started. */
    private GoalStateMachine<Goal> hookedMachine(List<String> log) {
        GoalStateMachine<Goal> hooked = new GoalStateMachine<>("Hooked", new TestMechanism(), Goal.class, Goal.STOP);
        hooked.addState(Goal.STOP, () -> log.add("body STOP"));
        hooked.addState(Goal.RUN, () -> log.add("body RUN"));
        hooked.addState(Goal.DONE, () -> log.add("body DONE"));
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

    /** A machine whose states record into a shared log, for the tests that build their own. */
    private GoalStateMachine<Goal> loggedMachine(String name, List<String> log) {
        GoalStateMachine<Goal> machine = new GoalStateMachine<>(name, new TestMechanism(), Goal.class, Goal.STOP);
        for (Goal goal : Goal.values()) {
            machine.addState(goal, () -> log.add(name + " " + goal));
        }
        return machine;
    }

    @Test
    void requestSwitchesBeforeItReturns() {
        runScheduler(1);

        goals.request(Goal.RUN);

        assertEquals(Goal.RUN, goals.getActive());
        assertEquals(List.of(Goal.STOP, Goal.RUN), entered);
    }

    @Test
    void requestsCascadeThroughNestedMachinesInOneCall() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        GoalStateMachine<Goal> leaf = loggedMachine("leaf", log);
        leaf.start();
        GoalStateMachine<Goal> mid = new GoalStateMachine<>("mid", new TestMechanism(), Goal.class, Goal.STOP);
        mid.addState(Goal.STOP, () -> leaf.request(Goal.STOP));
        mid.addState(Goal.RUN, () -> leaf.request(Goal.RUN));
        mid.addState(Goal.DONE, () -> leaf.request(Goal.DONE));
        mid.start();
        GoalStateMachine<Goal> top = new GoalStateMachine<>("top", new TestMechanism(), Goal.class, Goal.STOP);
        top.addState(Goal.STOP, () -> mid.request(Goal.STOP));
        top.addState(Goal.RUN, () -> mid.request(Goal.RUN));
        top.addState(Goal.DONE, () -> mid.request(Goal.DONE));
        top.start();
        runScheduler(3);

        top.request(Goal.RUN);

        assertEquals(Goal.RUN, mid.getActive());
        assertEquals(Goal.RUN, leaf.getActive());
    }

    @Test
    void requestCommandReachesTheLeafInTheLoopItRuns() {
        runScheduler(1);

        scheduler.schedule(goals.requestCommand(Goal.RUN));
        runScheduler(1);

        assertEquals(Goal.RUN, goals.getActive());
    }

    @Test
    void transitionWhoseConditionIsAlreadyTrueFiresOnEntry() {
        runIsDone = true;
        runScheduler(1);

        goals.request(Goal.RUN);

        // No loop has run since the request, yet the machine has already passed through RUN.
        assertEquals(Goal.DONE, goals.getActive());
        assertEquals(List.of(Goal.STOP, Goal.RUN, Goal.DONE), entered);
    }

    @Test
    void requestMadeWhileNotRunningWinsOverTheInitialState() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        GoalStateMachine<Goal> machine = loggedMachine("early", log);
        machine.start();

        machine.request(Goal.RUN);
        assertEquals(List.of(), log);
        runScheduler(1);

        assertEquals(Goal.RUN, machine.getActive());
        assertEquals(List.of("early RUN"), log);
    }

    @Test
    void addStateShorthandRunsInOrderWithEnterHooks() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        GoalStateMachine<Goal> machine = new GoalStateMachine<>("order", new TestMechanism(), Goal.class, Goal.STOP);
        machine.addState(Goal.STOP, () -> log.add("STOP"));
        machine.addState(Goal.RUN, () -> log.add("shorthand"));
        machine.onEnter(Goal.RUN, () -> log.add("hook"));
        machine.addState(Goal.DONE);
        machine.start();
        runScheduler(1);

        machine.request(Goal.RUN);

        // Both ran inside the request, shorthand first because it was declared first.
        assertEquals(List.of("STOP", "shorthand", "hook"), log);
    }

    @Test
    void stateWithNothingToDoIsAllowed() {
        scheduler.cancelAll();
        GoalStateMachine<Goal> machine = new GoalStateMachine<>("bare", new TestMechanism(), Goal.class, Goal.STOP);
        machine.addState(Goal.STOP);
        machine.addState(Goal.RUN);
        machine.addState(Goal.DONE);
        machine.start();
        runScheduler(1);

        machine.request(Goal.DONE);

        assertEquals(Goal.DONE, machine.getActive());
    }

    @Test
    void declaringAStateTwiceIsRejected() {
        GoalStateMachine<Goal> machine = new GoalStateMachine<>("twice", new TestMechanism(), Goal.class, Goal.STOP);
        machine.addState(Goal.RUN, () -> {});

        assertThrows(IllegalArgumentException.class, () -> machine.addState(Goal.RUN));
        assertThrows(IllegalArgumentException.class, () -> machine.addState(Goal.RUN, c -> {}));
    }

    @Test
    void conflictingTransitionsAreReportedInsteadOfHanging() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        GoalStateMachine<Goal> machine = loggedMachine("cycle", log);
        machine.addTransition(Goal.RUN, Goal.DONE, () -> true);
        machine.addTransition(Goal.DONE, Goal.RUN, () -> true);
        machine.start();
        runScheduler(1);

        assertThrows(IllegalStateException.class, () -> machine.request(Goal.RUN));
        // The machine must still be usable after the error.
        assertTrue(log.size() < 50);
    }

    @Test
    void transitionToTheSameStateIsRejected() {
        GoalStateMachine<Goal> machine = new GoalStateMachine<>("self", new TestMechanism(), Goal.class, Goal.STOP);

        assertThrows(IllegalArgumentException.class, () -> machine.addTransition(Goal.RUN, Goal.RUN, () -> true));
    }

    /**
     * A machine whose RUN state has an apply step and a behavior that waits for {@code ready}. The
     * log shows exactly what ran and when.
     */
    private GoalStateMachine<Goal> behaviorMachine(Mechanism owner, List<String> log, boolean[] ready) {
        GoalStateMachine<Goal> machine = new GoalStateMachine<>("behavior", owner, Goal.class, Goal.STOP);
        machine.addState(Goal.STOP, () -> log.add("apply STOP"));
        machine.addState(Goal.RUN, () -> log.add("apply RUN"), c -> {
            log.add("start RUN");
            try {
                c.waitUntil(() -> ready[0]);
                log.add("finish RUN");
            } finally {
                log.add("unwound RUN");
            }
        });
        machine.addState(Goal.DONE, c -> log.add("start DONE"));
        return machine;
    }

    @Test
    void behaviorStartsInTheMachinesNextTurnNotInTheRequest() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        GoalStateMachine<Goal> machine = behaviorMachine(new TestMechanism(), log, new boolean[] {false});
        machine.start();
        runScheduler(1);
        log.clear();

        machine.request(Goal.RUN);
        // The state is already active and its apply step has run, but the coroutine has not started.
        assertEquals(Goal.RUN, machine.getActive());
        assertEquals(List.of("apply RUN"), log);

        runScheduler(1);
        // Forking from the machine's command starts the body inside that same turn.
        assertEquals(List.of("apply RUN", "start RUN"), log);
    }

    @Test
    void behaviorCanUseTheCoroutine() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        boolean[] ready = {false};
        GoalStateMachine<Goal> machine = behaviorMachine(new TestMechanism(), log, ready);
        machine.start();
        runScheduler(1);
        machine.request(Goal.RUN);
        runScheduler(3);
        assertFalse(log.contains("finish RUN"));

        ready[0] = true;
        runScheduler(2);

        assertTrue(log.contains("finish RUN"));
        // Finishing does not end the state.
        assertEquals(Goal.RUN, machine.getActive());
    }

    @Test
    void behaviorIsCanceledTheMomentItsStateIsLeft() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        boolean[] ready = {false};
        GoalStateMachine<Goal> machine = behaviorMachine(new TestMechanism(), log, ready);
        machine.start();
        runScheduler(1);
        machine.request(Goal.RUN);
        runScheduler(2);

        machine.request(Goal.STOP);

        // Canceled by the request itself, so even a condition that is true right now never resumes it.
        ready[0] = true;
        runScheduler(3);
        assertFalse(log.contains("finish RUN"));
    }

    @Test
    void canceledBehaviorDoesNotRunItsFinallyBlock() {
        // This is how command3 cancels, not something the machine can change. It is pinned here so
        // nobody puts cleanup in a behavior's finally block. Use onExit for cleanup, which does run.
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        GoalStateMachine<Goal> machine = behaviorMachine(new TestMechanism(), log, new boolean[] {false});
        machine.onExit(Goal.RUN, () -> log.add("exit hook RUN"));
        machine.start();
        runScheduler(1);
        machine.request(Goal.RUN);
        runScheduler(2);

        machine.request(Goal.STOP);
        runScheduler(2);

        assertFalse(log.contains("unwound RUN"));
        assertTrue(log.contains("exit hook RUN"));
    }

    @Test
    void behaviorNeverStartsForAStateLeftBeforeItsTurn() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        GoalStateMachine<Goal> machine = behaviorMachine(new TestMechanism(), log, new boolean[] {false});
        machine.start();
        runScheduler(1);
        log.clear();

        machine.request(Goal.RUN);
        machine.request(Goal.DONE);
        runScheduler(1);

        assertEquals(List.of("apply RUN", "start DONE"), log);
    }

    @Test
    void behaviorIsCanceledWhenTheRobotIsDisabled() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        boolean[] ready = {false};
        GoalStateMachine<Goal> machine = behaviorMachine(new TestMechanism(), log, ready);
        machine.start();
        runScheduler(1);
        machine.request(Goal.RUN);
        runScheduler(2);

        setEnabled(false);
        runScheduler(2);
        ready[0] = true;
        runScheduler(3);

        assertFalse(machine.isRunning());
        assertFalse(log.contains("finish RUN"));
        setEnabled(true);
    }

    @Test
    void behaviorIsCanceledByAnOverrideCommandAndNotResumedMidway() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        boolean[] ready = {false};
        Mechanism owner = new TestMechanism();
        GoalStateMachine<Goal> machine = behaviorMachine(owner, log, ready);
        machine.start();
        runScheduler(1);
        machine.request(Goal.RUN);
        runScheduler(2);

        Command override = owner.run(c -> c.park()).named("Override");
        scheduler.schedule(override);
        runScheduler(2);
        ready[0] = true;
        runScheduler(3);
        assertFalse(log.contains("finish RUN"));

        scheduler.cancel(override);
        runScheduler(3);
        // The machine starts over in its initial state, so RUN's behavior does not come back.
        assertEquals(Goal.STOP, machine.getActive());
        assertFalse(log.contains("finish RUN"));
    }

    @Test
    void behaviorsInNestedMachinesAllStartInTheSameLoop() {
        scheduler.cancelAll();
        List<String> log = new ArrayList<>();
        GoalStateMachine<Goal> leaf = new GoalStateMachine<>("leaf", new TestMechanism(), Goal.class, Goal.STOP);
        leaf.addState(Goal.STOP, c -> log.add("leaf STOP"));
        leaf.addState(Goal.RUN, c -> log.add("leaf RUN"));
        leaf.addState(Goal.DONE, c -> log.add("leaf DONE"));
        leaf.start();
        GoalStateMachine<Goal> mid = new GoalStateMachine<>("mid", new TestMechanism(), Goal.class, Goal.STOP);
        mid.addState(Goal.STOP, () -> leaf.request(Goal.STOP), c -> log.add("mid STOP"));
        mid.addState(Goal.RUN, () -> leaf.request(Goal.RUN), c -> log.add("mid RUN"));
        mid.addState(Goal.DONE, () -> leaf.request(Goal.DONE), c -> log.add("mid DONE"));
        mid.start();
        GoalStateMachine<Goal> top = new GoalStateMachine<>("top", new TestMechanism(), Goal.class, Goal.STOP);
        top.addState(Goal.STOP, () -> mid.request(Goal.STOP), c -> log.add("top STOP"));
        top.addState(Goal.RUN, () -> mid.request(Goal.RUN), c -> log.add("top RUN"));
        top.addState(Goal.DONE, () -> mid.request(Goal.DONE), c -> log.add("top DONE"));
        top.start();
        runScheduler(3);
        log.clear();

        top.request(Goal.RUN);
        assertEquals(Goal.RUN, leaf.getActive());
        assertEquals(List.of(), log);

        runScheduler(1);
        // One loop for the whole tree, not one per level.
        assertTrue(log.containsAll(List.of("top RUN", "mid RUN", "leaf RUN")));
    }
}
