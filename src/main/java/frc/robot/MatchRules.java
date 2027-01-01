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

import java.util.EnumMap;
import java.util.Map;
import java.util.Optional;
import java.util.Random;
import org.wpilib.driverstation.Alliance;

/**
 * The 2026 (REBUILT) rules for when a hub is active, and what fuel is worth. It knows nothing about
 * the simulation: time and fuel go in, hub status and points come out.
 *
 * <p>Rules are from the <a
 * href="https://firstfrc.blob.core.windows.net/frc2026/Manual/HTML/2026GameManual.htm">2026 Game
 * Manual</a>:
 *
 * <ul>
 *   <li>Table 6-2: auto is 20 s. Teleop is 140 s: a 10 s transition shift, four 25 s alliance shifts,
 *       and a 30 s end game.
 *   <li>Section 6.4.1 and Table 6-3: both hubs are active in auto, the transition shift and the end
 *       game. In alliance shifts only one is, and they take turns. The alliance that scored more
 *       fuel in auto is inactive first. If it's a tie, the field picks at random.
 *   <li>Section 6.5: fuel keeps counting for 3 s after a hub deactivates, after auto and after teleop.
 *   <li>Table 6-4: fuel is worth 1 point in an active hub, in auto and teleop, and 0 in an inactive
 *       one.
 * </ul>
 *
 * The manual doesn't spell out these two, so they are ASSUMED:
 *
 * <ul>
 *   <li>Fuel in the 3 s after auto helps decide who won auto. (WPILib's <a
 *       href="https://docs.wpilib.org/en/stable/docs/yearly-overview/2026-game-data.html">game data
 *       page</a> agrees: the field announces the winner about 3 s after auto, once fuel is counted.)
 *   <li>Fuel counts for the alliance that owns the hub, no matter who shot it.
 * </ul>
 *
 * Tower (climb) points, ranking points and fouls are not included.
 */
public final class MatchRules {
    /** Points for each fuel in an active hub during auto. */
    public static final int AUTO_FUEL_POINTS = 1;
    /** Points for each fuel in an active hub during teleop. */
    public static final int TELEOP_FUEL_POINTS = 1;
    /** How long fuel still counts after a hub deactivates, in seconds. */
    public static final double GRACE_SECONDS = 3.0;

    /** What the driver station is telling the robot to do. */
    public enum Mode {
        DISABLED,
        AUTO,
        TELEOP,
        /** Enabled in some other mode, which is never part of a match. */
        OTHER
    }

    /** Part of a match. Teleop is everything from TRANSITION to END_GAME. */
    public enum Period {
        /** There is no match clock. Both hubs are active and all fuel counts. */
        PRACTICE(0.0),
        AUTO(0.0),
        /** Auto is over and teleop hasn't started. */
        AFTER_AUTO(0.0),
        TRANSITION(130.0),
        SHIFT_1(105.0),
        SHIFT_2(80.0),
        SHIFT_3(55.0),
        SHIFT_4(30.0),
        END_GAME(0.0),
        AFTER_MATCH(0.0);

        /** Time left in teleop when this period ends, in seconds. Only used for teleop. */
        private final double end;

        Period(double end) {
            this.end = end;
        }

        private boolean isTeleop() {
            return compareTo(TRANSITION) >= 0 && compareTo(END_GAME) <= 0;
        }

        private boolean isAllianceShift() {
            return compareTo(SHIFT_1) >= 0 && compareTo(SHIFT_4) <= 0;
        }

        private static Period inTeleop(double matchTime) {
            for (Period period : values()) {
                if (period.isTeleop() && matchTime > period.end) {
                    return period;
                }
            }
            return END_GAME;
        }
    }

    /** Whether fuel counts in a hub. */
    public enum HubStatus {
        ACTIVE,
        /** Deactivated less than {@link #GRACE_SECONDS} ago, so fuel still counts. */
        STILL_COUNTING,
        INACTIVE;

        /** Returns whether fuel is worth points. */
        public boolean counts() {
            return this != INACTIVE;
        }
    }

    private final Random random;
    private final Map<Alliance, Integer> autoFuel = new EnumMap<>(Alliance.class);
    private final Map<Alliance, Integer> points = new EnumMap<>(Alliance.class);
    // How each hub was when teleop stopped, which might be early if the robot gets disabled
    private final Map<Alliance, HubStatus> statusAtEnd = new EnumMap<>(Alliance.class);

    private Period period = Period.PRACTICE;
    private double matchTime = -1.0;
    private double clock = 0.0;
    private double endClock = 0.0; // When auto or teleop ended
    private Mode modeSinceEnd = Mode.DISABLED;
    private Optional<Alliance> firstInactive = Optional.empty();

    /**
     * Starts in practice.
     *
     * @param random decides who is inactive first if auto is a tie
     */
    public MatchRules(Random random) {
        this.random = random;
        reset(Period.PRACTICE);
    }

    /**
     * Moves on to the present. Call often, such as once per robot loop.
     *
     * <p>A match starts when the robot is enabled with time on the match clock. Disabling the robot in
     * teleop ends the match, and enabling it again starts another one.
     *
     * @param mode what the robot is being told to do
     * @param matchTime seconds left in auto or teleop, as the driver station reports it. Zero or less
     *     means that no match clock is running.
     * @param clock any clock that keeps counting up, in seconds. It times the 3 s after auto and after
     *     teleop, when the match clock is stopped.
     */
    public void update(Mode mode, double matchTime, double clock) {
        boolean clockRunning = matchTime > 0.0;

        if (mode == Mode.AUTO && clockRunning) {
            if (period != Period.AUTO) {
                reset(Period.AUTO);
            }
        } else if (mode == Mode.TELEOP && clockRunning) {
            if (!period.isTeleop()) {
                if (period != Period.AUTO && period != Period.AFTER_AUTO) {
                    reset(Period.TRANSITION); // A match without an auto
                }
                firstInactive = Optional.of(pickFirstInactive());
            }
            period = Period.inTeleop(matchTime);
        } else if (period == Period.AUTO) {
            end(Period.AFTER_AUTO, mode, clock);
        } else if (period.isTeleop()) {
            for (Alliance alliance : Alliance.values()) {
                statusAtEnd.put(alliance, getHubStatus(alliance));
            }
            end(Period.AFTER_MATCH, mode, clock);
        } else if (mode == Mode.DISABLED) {
            modeSinceEnd = Mode.DISABLED;
        } else if (period != Period.PRACTICE && mode != modeSinceEnd) {
            // Enabled again, but without a match clock. (Still being enabled in the same mode when time
            // runs out is just the end of the match.)
            reset(Period.PRACTICE);
        }
        this.matchTime = matchTime;
        this.clock = clock;
    }

    private void reset(Period newPeriod) {
        period = newPeriod;
        firstInactive = Optional.empty();
        for (Alliance alliance : Alliance.values()) {
            autoFuel.put(alliance, 0);
            points.put(alliance, 0);
        }
    }

    private void end(Period newPeriod, Mode mode, double now) {
        period = newPeriod;
        modeSinceEnd = mode;
        endClock = now;
    }

    private Alliance pickFirstInactive() {
        int red = autoFuel.get(Alliance.RED);
        int blue = autoFuel.get(Alliance.BLUE);
        boolean redIsFirst = red == blue ? random.nextBoolean() : red > blue;
        return redIsFirst ? Alliance.RED : Alliance.BLUE;
    }

    /**
     * Counts fuel that just went into a hub.
     *
     * @param hub whose hub it went into
     * @param fuel how many
     */
    public void addFuel(Alliance hub, int fuel) {
        if (!getHubStatus(hub).counts()) {
            return;
        }
        boolean isAuto = period == Period.AUTO || period == Period.AFTER_AUTO;
        if (isAuto) {
            autoFuel.merge(hub, fuel, Integer::sum);
        }
        points.merge(hub, fuel * (isAuto ? AUTO_FUEL_POINTS : TELEOP_FUEL_POINTS), Integer::sum);
    }

    /**
     * Overrules whose hub is inactive first, like the field can. Does nothing outside of teleop,
     * because it isn't decided yet.
     *
     * @param alliance whose hub is inactive in shifts 1 and 3
     */
    public void setFirstInactive(Alliance alliance) {
        if (period.isTeleop()) {
            firstInactive = Optional.of(alliance);
        }
    }

    /** Returns whose hub is inactive in shifts 1 and 3. Empty until teleop starts. */
    public Optional<Alliance> getFirstInactive() {
        return firstInactive;
    }

    /** Returns whether fuel counts in an alliance's hub right now. */
    public HubStatus getHubStatus(Alliance alliance) {
        return switch (period) {
            case PRACTICE, AUTO, TRANSITION, END_GAME -> HubStatus.ACTIVE;
            case SHIFT_1, SHIFT_2, SHIFT_3, SHIFT_4 -> {
                boolean isOddShift = period == Period.SHIFT_1 || period == Period.SHIFT_3;
                boolean wasFirst = firstInactive.orElseThrow() == alliance;
                if (isOddShift != wasFirst) {
                    yield HubStatus.ACTIVE;
                }
                // An inactive hub was always active in the period before
                double shiftStart = Period.values()[period.ordinal() - 1].end;
                yield shiftStart - matchTime <= GRACE_SECONDS ? HubStatus.STILL_COUNTING : HubStatus.INACTIVE;
            }
            case AFTER_AUTO -> statusAfterEnd(HubStatus.ACTIVE);
            case AFTER_MATCH -> statusAfterEnd(statusAtEnd.get(alliance));
        };
    }

    private HubStatus statusAfterEnd(HubStatus before) {
        return before.counts() && clock - endClock <= GRACE_SECONDS ? HubStatus.STILL_COUNTING : HubStatus.INACTIVE;
    }

    /** Returns which part of the match it is. */
    public Period getPeriod() {
        return period;
    }

    /** Returns the seconds left in auto or teleop, like the timer on the field, or -1 if it isn't running. */
    public double getSecondsLeft() {
        return period == Period.AUTO || period.isTeleop() ? matchTime : -1.0;
    }

    /**
     * Returns the seconds until the next shift (or the end game) starts, or -1 outside of the
     * transition shift and alliance shifts.
     */
    public double getSecondsToNextShift() {
        return period == Period.TRANSITION || period.isAllianceShift() ? matchTime - period.end : -1.0;
    }

    /** Returns an alliance's points from fuel in this match, or since practice started. */
    public int getPoints(Alliance alliance) {
        return points.get(alliance);
    }

    /** Returns how much fuel an alliance scored in auto, which decides whose hub is inactive first. */
    public int getAutoFuel(Alliance alliance) {
        return autoFuel.get(alliance);
    }
}
