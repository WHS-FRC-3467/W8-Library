/*
 * Copyright (C) 2025 Windham Windup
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

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/**
 * Runs autos several times in the physics simulation and writes a report: how much fuel each run
 * scored, how long it took, what it hit, and how wrong the robot was about where it was.
 *
 * <p>Use it with {@code ./gradlew testAutos -Pphysics}. See physics/README.md.
 */
final class AutoReport {
    private static final Path FOLDER = Path.of("build", "auto-report");

    private AutoReport() {}

    /** Arguments: number of runs, BLUE or RED, then the names of the autos to run, or none for all. */
    public static void main(String[] args) {
        boolean allFinished = false;
        try {
            allFinished = report(args);
        } catch (Throwable e) {
            e.printStackTrace();
        }
        // Simulated devices leave threads running that would keep this process alive
        System.exit(allFinished ? 0 : 1);
    }

    /** Returns whether every run finished. */
    private static boolean report(String[] args) throws Exception {
        int runs = Integer.parseInt(args[0]);
        String alliance = args[1].toUpperCase(Locale.ROOT);
        if (!List.of("BLUE", "RED").contains(alliance)) {
            throw new IllegalArgumentException("The alliance must be blue or red, not " + args[1]);
        }
        FaultChooser.Fault fault = FaultChooser.requested(); // Fails now if there is no such fault
        List<String> known = AutoTrial.autoNames();
        List<String> autos = args.length > 2 ? Arrays.asList(args).subList(2, args.length) : known;
        for (String auto : autos) {
            if (!known.contains(auto)) {
                throw new IllegalArgumentException("There is no auto named " + auto + ". There are: " + known);
            }
        }

        StringBuilder html = new StringBuilder();
        List<String> failures = new ArrayList<>();
        int atOnce = AutoRun.AT_ONCE;
        System.out.printf("Running %d autos %d times each, %d at once%n", autos.size(), runs, atOnce);
        System.out.println("Fault: " + fault.label);
        ExecutorService pool = Executors.newFixedThreadPool(atOnce);
        try {
            List<List<Future<AutoRun>>> started = new ArrayList<>();
            for (String auto : autos) {
                Path folder = Files.createDirectories(FOLDER.resolve(auto.replaceAll("[^A-Za-z0-9-]", "_")));
                List<Future<AutoRun>> futures = new ArrayList<>();
                for (int run = 1; run <= runs; run++) {
                    int number = run;
                    futures.add(pool.submit(() -> AutoRun.run(auto, alliance, number, folder)));
                }
                started.add(futures);
            }
            for (int i = 0; i < autos.size(); i++) {
                List<AutoRun> finished = new ArrayList<>();
                for (Future<AutoRun> future : started.get(i)) {
                    try {
                        finished.add(future.get());
                    } catch (ExecutionException e) {
                        failures.add(e.getCause().getMessage()); // The other runs are still worth seeing
                    }
                }
                if (finished.isEmpty()) {
                    continue;
                }
                print(autos.get(i), finished);
                html.append(AutoReportHtml.section(
                        autos.get(i),
                        finished.stream()
                                .map(run ->
                                        new AutoReportHtml.Row(run.number(), run.results(), run.problems(), run.path()))
                                .toList()));
            }
        } finally {
            pool.shutdownNow();
        }
        Path report = FOLDER.resolve("report.html");
        Files.writeString(report, AutoReportHtml.page(alliance, fault.label, html.toString()));
        System.out.println("Report: " + report.toAbsolutePath());
        if (!failures.isEmpty()) {
            System.out.printf("%n%d runs are missing from the report:%n", failures.size());
            failures.forEach(failure -> System.out.println("  " + failure));
        }
        return failures.isEmpty();
    }

    private static void print(String auto, List<AutoRun> runs) {
        System.out.printf("%n%s: scored %s%n", auto, scores(runs));
        System.out.println("  run  scored  left  done at  position error  problems");
        for (AutoRun run : runs) {
            double finished = run.get("finishedSeconds");
            System.out.printf(
                    "  %3d  %6d  %4d  %7s  %12.2f m  %s%n",
                    run.number(),
                    run.scored(),
                    (int) run.get("held"),
                    Double.isNaN(finished) ? "never" : "%.1f s".formatted(finished),
                    run.get("endPoseError"),
                    String.join(", ", run.problems()));
        }
    }

    private static String scores(List<AutoRun> runs) {
        var scores = runs.stream().mapToInt(AutoRun::scored).summaryStatistics();
        return "%.1f fuel on average, %d to %d".formatted(scores.getAverage(), scores.getMin(), scores.getMax());
    }
}
