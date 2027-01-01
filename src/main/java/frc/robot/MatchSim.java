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

import frc.robot.MatchRules.Mode;
import java.util.EnumMap;
import java.util.Map;
import java.util.Optional;
import java.util.Random;
import java.util.function.DoubleSupplier;
import java.util.function.ToIntFunction;
import lombok.Getter;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.simulation.DriverStationSim;

/**
 * Plays the part of the field in a simulated match: follows the driver station's match clock, scores
 * fuel by {@link MatchRules}, and tells the robot whose hub is inactive first.
 *
 * <p>The robot gets that as game data, "R" or "B", when teleop starts, the same way as in a real
 * match. If someone typed their own game data in the simulator, theirs is used and never overwritten.
 */
public final class MatchSim {
    @Getter
    private final MatchRules rules;

    private final ToIntFunction<Alliance> totalFuel;
    private final DoubleSupplier clock;
    private final Map<Alliance, Integer> lastFuel = new EnumMap<>(Alliance.class);

    // The game data that we sent. Anything else came from someone else.
    private String sent = "";
    // What we had sent before that. Robot code sees changes slightly late, so it may still be there.
    private String replaced = "";

    /**
     * Creates a field with no match running.
     *
     * @param totalFuel all fuel that ever went into an alliance's hub, whether it counts or not
     * @param clock simulated time in seconds
     */
    public MatchSim(ToIntFunction<Alliance> totalFuel, DoubleSupplier clock) {
        this(totalFuel, clock, new Random());
    }

    /** As above, but with a chosen source of luck for ties in auto. */
    MatchSim(ToIntFunction<Alliance> totalFuel, DoubleSupplier clock, Random random) {
        this.totalFuel = totalFuel;
        this.clock = clock;
        rules = new MatchRules(random);
        for (Alliance alliance : Alliance.values()) {
            lastFuel.put(alliance, totalFuel.applyAsInt(alliance));
        }
    }

    /** Catches up with the driver station and the hubs, and logs. Call once per robot loop. */
    public void update() {
        // Fuel since the last loop went in before whatever changes now
        for (Alliance alliance : Alliance.values()) {
            int total = totalFuel.applyAsInt(alliance);
            rules.addFuel(alliance, total - lastFuel.put(alliance, total));
        }
        rules.update(mode(), DriverStationSim.getMatchTime(), clock.getAsDouble());
        updateGameData();
        log();
    }

    /** Asks the simulated driver station itself, because RobotState doesn't know the mode in tests. */
    private static Mode mode() {
        if (!DriverStationSim.getEnabled() || !DriverStationSim.getDsAttached()) {
            return Mode.DISABLED;
        }
        return switch (DriverStationSim.getRobotMode()) {
            case AUTONOMOUS -> Mode.AUTO;
            case TELEOPERATED -> Mode.TELEOP;
            default -> Mode.OTHER;
        };
    }

    private void updateGameData() {
        String data = MatchState.getGameData().orElse("");
        if (data.equals(sent)) {
            replaced = "";
        } else if (!data.isEmpty() && !data.equals(replaced)) {
            // Someone typed this. The hubs must agree with what the robot is being told.
            parse(data).ifPresent(rules::setFirstInactive);
            sent = "";
            replaced = "";
            return;
        }
        // Until it is decided, this takes back the answer from the last match
        String answer = rules.getFirstInactive()
                .map(alliance -> alliance == Alliance.RED ? "R" : "B")
                .orElse("");
        if (!answer.equals(sent)) {
            replaced = sent;
            sent = answer;
            DriverStationSim.setGameData(answer);
        }
    }

    private static Optional<Alliance> parse(String gameData) {
        return switch (gameData.charAt(0)) {
            case 'R' -> Optional.of(Alliance.RED);
            case 'B' -> Optional.of(Alliance.BLUE);
            default -> Optional.empty();
        };
    }

    private void log() {
        Logger.recordOutput("Physics/Match/Period", rules.getPeriod());
        Logger.recordOutput("Physics/Match/SecondsLeft", rules.getSecondsLeft());
        Logger.recordOutput("Physics/Match/SecondsToNextShift", rules.getSecondsToNextShift());
        Logger.recordOutput(
                "Physics/Match/FirstInactive",
                rules.getFirstInactive().map(Alliance::name).orElse(""));
        Logger.recordOutput("Physics/Match/BlueHub", rules.getHubStatus(Alliance.BLUE));
        Logger.recordOutput("Physics/Match/RedHub", rules.getHubStatus(Alliance.RED));
        Logger.recordOutput("Physics/Match/BluePoints", rules.getPoints(Alliance.BLUE));
        Logger.recordOutput("Physics/Match/RedPoints", rules.getPoints(Alliance.RED));
    }
}
