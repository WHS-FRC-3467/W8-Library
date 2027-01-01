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
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.AutoRun.StuckException;
import java.util.List;
import java.util.Properties;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

class AutoRunTest {
    private final AtomicInteger tries = new AtomicInteger();

    private static AutoRun goodRun() {
        Properties results = new Properties();
        results.setProperty("distance", "3.0");
        results.setProperty("finishedSeconds", "10.0");
        results.setProperty("hits", "");
        results.setProperty("maxPoseError", "0.0");
        results.setProperty("wrongHub", "0");
        return new AutoRun(1, results, List.of());
    }

    @Test
    void goodRunIsNotRepeated() throws Exception {
        AutoRun run = AutoRun.retryIfStuck(() -> {
            tries.incrementAndGet();
            return goodRun();
        });
        assertEquals(1, tries.get());
        assertEquals(List.of(), run.problems());
    }

    @Test
    void stuckRunIsTriedAgainAndReported() throws Exception {
        AutoRun run = AutoRun.retryIfStuck(() -> {
            if (tries.incrementAndGet() == 1) {
                throw new StuckException("stuck");
            }
            return goodRun();
        });
        assertEquals(2, tries.get());
        assertEquals(1, run.problems().size());
        assertTrue(run.problems().get(0).contains("stuck"));
    }

    @Test
    void givesUpAfterGettingStuckTwice() {
        assertThrows(
                StuckException.class,
                () -> AutoRun.retryIfStuck(() -> {
                    tries.incrementAndGet();
                    throw new StuckException("stuck");
                }));
        assertEquals(2, tries.get());
    }

    @Test
    void crashIsNotTriedAgain() {
        assertThrows(
                IllegalStateException.class,
                () -> AutoRun.retryIfStuck(() -> {
                    tries.incrementAndGet();
                    throw new IllegalStateException("crashed");
                }));
        assertEquals(1, tries.get());
    }
}
