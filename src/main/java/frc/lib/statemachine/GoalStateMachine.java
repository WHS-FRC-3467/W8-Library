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

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.EnumSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;

/**
 * A state machine that always runs on one {@link Mechanism} and moves between states named by an
 * enum. This is the building block for our "goal state" control structure:
 *
 * <ul>
 *   <li>Each enum value is one state. Code that should run the instant a state is entered goes in
 *       {@link #onEnter} (or the {@code addState(goal, Runnable)} shorthand for it). Code that
 *       needs a coroutine ({@code c.waitUntil(...)}, {@code c.wait(...)}) goes in the state's
 *       <b>behavior</b>, a command that runs while the state is active.
 *   <li>Other code never commands the hardware directly. It calls {@link #request(Enum)} and the
 *       machine switches to that state <b>right away, inside that call</b>.
 *   <li>States can also switch on their own with {@link #addTransition}, for example "go from
 *       AIM to SHOOT once the flywheel is at speed".
 * </ul>
 *
 * <p>Transitions are computed synchronously. Enter hooks that request goals from other machines
 * (the superstructure asking the shooter, the shooter asking the flywheel) switch all of them in
 * the same call, so the whole tree changes state without waiting for any scheduler loop. After
 * every state entry the machine also re-checks its own transitions immediately, so a transition
 * whose condition is already true fires at once. Conditions that change on their own (sensors) are
 * checked once per scheduler loop.
 *
 * <p>Behaviors are started by the machine's own command, so one starts the next time that command
 * gets its turn, at most one loop after the state was entered. This delay does not add up across
 * nested machines, because every machine's enter hooks have already run by then. A behavior is
 * canceled the moment its state is left, and also when the machine stops (disable or an override
 * command). Canceling drops the coroutine without running its {@code finally} blocks, so cleanup
 * belongs in {@link #onExit}.
 *
 * <p>Don't put a state's initial requests to other machines in its behavior: they would wait for
 * the behavior to start, which brings back a loop per level. Requests that follow a wait ("once the
 * slide is clear, start the roller") are what behaviors are for. A behavior must never request a
 * goal from its own machine, because that cancels the behavior that is making the request.
 *
 * <p>The machine is installed as the owning mechanism's default command by {@link #start()}. That
 * gives it the lifecycle we want for free: it stops when the robot is disabled, starts again from
 * the initial state when the robot is enabled, and steps aside if a normal command (homing, SysId,
 * a manual override) takes the mechanism, then resumes when that command ends. While the machine is
 * not running, requests are remembered and applied when it runs again.
 *
 * <pre>{@code
 * public class Roller implements Mechanism {
 *     public enum Goal { STOP, INTAKE }
 *
 *     private final GoalStateMachine<Goal> goals =
 *             new GoalStateMachine<>("Roller", this, Goal.class, Goal.STOP);
 *
 *     public Roller(FlywheelActuator<?> io) {
 *         goals.addState(Goal.STOP, () -> io.runBrake());
 *         goals.addState(Goal.INTAKE, () -> io.runCurrent(Amps.of(40)));
 *         goals.start();
 *     }
 *
 *     public void request(Goal goal) {
 *         goals.request(goal);
 *     }
 * }
 * }</pre>
 *
 * @param <G> the enum that names this machine's states
 */
public class GoalStateMachine<G extends Enum<G>> {
    /** A state-to-state transition that was declared before {@link #start()}. */
    private record Transition<G>(G from, G to, BooleanSupplier condition) {}

    private final String name;
    private final Mechanism owner;
    private final Class<G> goalType;
    private final G initialGoal;

    /** The most state changes one pass may make. More than this means transitions are cycling. */
    private final int maxChain;

    private final Set<G> declared;
    private final Map<G, Consumer<Coroutine>> behaviorBodies;
    private final Map<G, Command> behaviors;
    private final Map<G, List<Transition<G>>> transitions;
    private final Map<G, List<Runnable>> enterHooks;
    private final Map<G, List<Runnable>> exitHooks;

    private Command defaultCommand = null;

    /** The state the machine is in right now. */
    private G active;

    /** The state somebody asked for that the machine has not switched to yet, or null. */
    private G pendingRequest = null;

    /** The most recent request, kept only for logging. */
    private G lastRequested;

    /** The command running the active state's behavior, or null. */
    private Command runningBehavior = null;

    /** Counts state entries, so the machine's command can tell when it owes a behavior a start. */
    private int entryCount = 0;

    /** True while {@link #settle()} is on the stack, so nested calls leave the work to it. */
    private boolean settling = false;

    /**
     * Creates a goal state machine. Add states with {@link #addState}, then call {@link #start()}.
     *
     * @param name name used for logging and for the commands this machine creates
     * @param owner the mechanism the states control. The machine's command requires it.
     * @param goalType the enum class that names the states
     * @param initialGoal the state to start in every time the machine starts (on enable, or after
     *     another command gives the mechanism back)
     */
    public GoalStateMachine(String name, Mechanism owner, Class<G> goalType, G initialGoal) {
        this.name = name;
        this.owner = owner;
        this.goalType = goalType;
        this.initialGoal = initialGoal;
        this.maxChain = goalType.getEnumConstants().length + 1;
        this.declared = EnumSet.noneOf(goalType);
        this.behaviorBodies = new EnumMap<>(goalType);
        this.behaviors = new EnumMap<>(goalType);
        this.transitions = new EnumMap<>(goalType);
        this.enterHooks = new EnumMap<>(goalType);
        this.exitHooks = new EnumMap<>(goalType);
        this.active = initialGoal;
        this.lastRequested = initialGoal;
    }

    /**
     * Declares a state with nothing to do by itself. Every enum value needs a state before {@link
     * #start()}. Add code to it with {@link #onEnter} or {@link #onExit}.
     *
     * @param goal the state being declared
     */
    public void addState(G goal) {
        requireNotStarted();
        if (!declared.add(goal)) {
            throw new IllegalArgumentException(name + " already has a state for " + goal);
        }
    }

    /**
     * Declares a state whose code runs once each time it is entered. This is shorthand for {@link
     * #addState(Enum)} followed by {@link #onEnter}, so the code runs immediately, on the stack of
     * whoever caused the switch, and in order with any other enter hooks. It must not wait. The
     * state keeps holding after it returns, until a request or transition moves the machine on.
     *
     * <p>Use this for states that set hardware setpoints or request goals from other machines.
     *
     * @param goal the state being declared
     * @param onEnter the code to run on entering the state
     */
    public void addState(G goal, Runnable onEnter) {
        addState(goal);
        onEnter(goal, onEnter);
    }

    /**
     * Declares a state with a behavior. The body runs as a command while the state is active, so it
     * can use the coroutine. It starts at most one loop after the state is entered and is canceled
     * the moment the state is left. When it returns, the state keeps holding.
     *
     * @param goal the state being declared
     * @param behavior the command body to run while in the state
     */
    public void addState(G goal, Consumer<Coroutine> behavior) {
        addState(goal);
        behaviorBodies.put(goal, behavior);
    }

    /**
     * Declares a state with both enter code and a behavior. Shorthand for {@link
     * #addState(Enum, Consumer)} followed by {@link #onEnter}.
     *
     * @param goal the state being declared
     * @param onEnter the code to run immediately on entering the state
     * @param behavior the command body to run while in the state
     */
    public void addState(G goal, Runnable onEnter, Consumer<Coroutine> behavior) {
        addState(goal, behavior);
        onEnter(goal, onEnter);
    }

    /**
     * Adds code that runs every time the machine enters a state, however it got there (request or
     * automatic transition). It runs immediately, inside the switch, so requests it makes of other
     * machines take effect in the same call. It must not wait. Hooks run in the order they were
     * added.
     *
     * @param goal the state being entered
     * @param hook the code to run
     */
    public void onEnter(G goal, Runnable hook) {
        requireNotStarted();
        enterHooks.computeIfAbsent(goal, g -> new ArrayList<>()).add(hook);
    }

    /**
     * Adds code that runs every time the machine leaves a state, however it leaves (request or
     * automatic transition). It runs before the next state is entered, so it sees the mechanism as
     * the leaving state left it. Hooks run in the order they were added. They do not run when the
     * machine stops because of a disable or an override command.
     *
     * @param goal the state being left
     * @param hook the code to run
     */
    public void onExit(G goal, Runnable hook) {
        requireNotStarted();
        exitHooks.computeIfAbsent(goal, g -> new ArrayList<>()).add(hook);
    }

    /**
     * Makes the machine switch from one state to another by itself when a condition is true. The
     * condition is checked right after every entry into {@code from}, then every loop while in it.
     * Automatic transitions are checked before requests, in the order they were added.
     *
     * <p>The condition is level-triggered: if it is already true when {@code from} is entered, the
     * machine leaves at once. Two states whose conditions are both true would switch back and forth
     * forever, so that is reported as an error instead of hanging the robot.
     *
     * @param from the state the machine must be in
     * @param to the state to switch to
     * @param condition checked while in {@code from}
     */
    public void addTransition(G from, G to, BooleanSupplier condition) {
        requireNotStarted();
        if (from == to) {
            throw new IllegalArgumentException(name + " cannot add a transition from " + from + " to itself");
        }
        transitions.computeIfAbsent(from, g -> new ArrayList<>()).add(new Transition<>(from, to, condition));
    }

    /**
     * Installs the machine as the owner's default command. Call this once, at the end of the
     * mechanism's constructor, after every state and transition has been added.
     */
    public void start() {
        requireNotStarted();
        for (G goal : goalType.getEnumConstants()) {
            if (!declared.contains(goal)) {
                throw new IllegalStateException(name + " has no state for " + goal + ". Add one with addState().");
            }
        }

        // Behaviors hold no requirements. The machine's own command owns the mechanism, and forking
        // them from it makes them children, so they are canceled whenever it stops.
        behaviorBodies.forEach(
                (goal, body) -> behaviors.put(goal, Command.noRequirements(body).named(name + "/" + goal)));

        // Every switch caused by a request happens in request(). This command brings the machine
        // to life, watches conditions that change by themselves, and starts behaviors.
        defaultCommand = owner.run(c -> {
                    begin();
                    int launched = -1;
                    while (true) {
                        if (launched != entryCount) {
                            launched = entryCount;
                            Command behavior = behaviors.get(active);
                            if (behavior != null) {
                                runningBehavior = behavior;
                                c.fork(behavior);
                            }
                        }
                        c.yield();
                        settle();
                    }
                })
                .withPriority(Command.LOWEST_PRIORITY)
                .named(name + " Goals");
        owner.setDefaultCommand(defaultCommand);

        log();
    }

    /**
     * Asks the machine to switch to a state. If the machine is running, the switch happens before
     * this method returns, including every request the new state makes of other machines.
     * Requesting the state the machine is already in does nothing (and drops any earlier request
     * that has not been handled yet).
     *
     * <p>If the machine is not running (robot disabled, or another command has the mechanism), the
     * request is remembered and applied as soon as the machine runs again.
     *
     * @param goal the state to switch to
     */
    public void request(G goal) {
        lastRequested = goal;
        boolean running = isRunning();
        pendingRequest = (goal == active && running) ? null : goal;
        log();
        if (running) {
            settle();
        }
    }

    /**
     * Makes a command that requests a state and finishes immediately. Use this for button bindings
     * and inside autos.
     *
     * @param goal the state to request
     * @return a command that calls {@link #request(Enum)} once
     */
    public Command requestCommand(G goal) {
        return Command.noRequirements(c -> request(goal)).named(name + " Request " + goal);
    }

    /**
     * Gets the state the machine is in. While the machine is not running this is the last state it
     * was in.
     *
     * @return the active state
     */
    public G getActive() {
        return active;
    }

    /**
     * Makes a trigger that is true while the machine is running and in the given state.
     *
     * @param goal the state to check for
     * @return a trigger for that state
     */
    public Trigger is(G goal) {
        return new Trigger(() -> active == goal && isRunning());
    }

    /**
     * Checks whether the machine currently controls its mechanism. False while disabled and while
     * another command has taken the mechanism.
     *
     * @return true if the machine is running
     */
    public boolean isRunning() {
        return defaultCommand != null && owner.getRegisteredScheduler().isRunning(defaultCommand);
    }

    /** Enters the starting state when the machine's command starts running. */
    private void begin() {
        // A request made while the machine was stopped wins over the initial state.
        G first = pendingRequest != null ? pendingRequest : initialGoal;
        pendingRequest = null;
        runningBehavior = null;
        settling = true;
        try {
            // A fresh start is not a transition out of the old state, so no exit hooks run.
            enter(first);
        } finally {
            settling = false;
        }
        settle();
    }

    /**
     * Switches states until nothing more wants to switch. Called after every request and once per
     * loop. If it is called from inside itself (an enter hook that requests from this same machine)
     * the outer call picks the work up.
     */
    private void settle() {
        if (settling) {
            return;
        }
        settling = true;
        try {
            for (int changes = 0; ; changes++) {
                G next = nextGoal();
                if (next == null) {
                    return;
                }
                if (changes >= maxChain) {
                    throw new IllegalStateException(name + " switched states " + maxChain
                            + " times in one pass, last to " + next + ". Its transition conditions are cycling.");
                }
                exit(active);
                enter(next);
            }
        } finally {
            settling = false;
        }
    }

    /** Picks the next state: an automatic transition first, then a pending request. Or null. */
    private G nextGoal() {
        for (Transition<G> transition : transitions.getOrDefault(active, List.of())) {
            if (transition.condition().getAsBoolean()) {
                return transition.to();
            }
        }
        if (pendingRequest != null) {
            G requested = pendingRequest;
            pendingRequest = null;
            if (requested != active) {
                return requested;
            }
        }
        return null;
    }

    private void exit(G goal) {
        exitHooks.getOrDefault(goal, List.of()).forEach(Runnable::run);
        if (runningBehavior != null) {
            owner.getRegisteredScheduler().cancel(runningBehavior);
            runningBehavior = null;
        }
    }

    private void enter(G goal) {
        active = goal;
        entryCount++;
        log();
        enterHooks.getOrDefault(goal, List.of()).forEach(Runnable::run);
    }

    private void requireNotStarted() {
        if (defaultCommand != null) {
            throw new IllegalStateException(name + " has already been started");
        }
    }

    private void log() {
        Logger.recordOutput(name + "/ActiveState", active.name());
        Logger.recordOutput(name + "/RequestedState", lastRequested.name());
    }
}
