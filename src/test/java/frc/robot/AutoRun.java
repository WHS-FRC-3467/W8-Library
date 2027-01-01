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

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Properties;
import java.util.concurrent.Callable;
import java.util.concurrent.TimeUnit;
import java.util.stream.Collectors;

/** Results of running an auto once with {@link AutoTrial}. */
record AutoRun(int number, Properties results, List<double[]> path) {
    /** How many to run at the same time. More than this don't finish any sooner. */
    static final int AT_ONCE = Math.max(1, Runtime.getRuntime().availableProcessors() / 2);

    // When to warn
    private static final double POSE_ERROR_METERS = 0.3;

    private static final String STUCK_BEFORE = "stuckBefore";
    private static final String SETTINGS_LOST = "settingsLost";
    /** CANUpdateThread writes this when it gives up. */
    private static final String CONFIG_FAILED = "CTRE config failed";

    /** A run that had to be stopped because it took far too long. */
    static class StuckException extends RuntimeException {
        private static final long serialVersionUID = 1L;

        StuckException(String message) {
            super(message);
        }
    }

    double get(String name) {
        return Double.parseDouble(results.getProperty(name));
    }

    int scored() {
        return (int) get("scored");
    }

    List<String> hits() {
        String hits = results.getProperty("hits");
        return hits.isEmpty() ? List.of() : List.of(hits.split("; "));
    }

    /** What someone should look at before trusting this auto. */
    List<String> problems() {
        List<String> problems = new ArrayList<>();
        if (get("distance") < 0.1) {
            problems.add("never moved");
        }
        if (Double.isNaN(get("finishedSeconds"))) {
            problems.add("not finished after " + Math.round(AutoTrial.AUTO_SECONDS) + " s");
        }
        hits().forEach(hit -> problems.add("hit " + hit));
        if (get("maxPoseError") > POSE_ERROR_METERS) {
            problems.add("lost track of its position by %.2f m".formatted(get("maxPoseError")));
        }
        if (get("wrongHub") > 0) {
            problems.add("scored %d in the wrong hub".formatted((int) get("wrongHub")));
        }
        if (results.containsKey(STUCK_BEFORE)) {
            problems.add("got stuck the first time, this is the second try");
        }
        if (results.containsKey(SETTINGS_LOST)) {
            problems.add("a simulated motor may have missed its settings, because the computer was too busy");
        }
        return problems;
    }

    /**
     * Runs an auto once in a new process that is set up like this one. If that gets stuck, it tries one more time.
     *
     * @param number of the run. The same number has the same small errors in placing the robot and in shots
     * @param folder for the results
     */
    static AutoRun run(String auto, String alliance, int number, Path folder) throws Exception {
        Files.deleteIfExists(stuckLog(folder, number)); // From an earlier report
        return retryIfStuck(() -> runOnce(auto, alliance, number, folder));
    }

    /** Only tries again after getting stuck. A crash would happen again, because the same run always goes the same way. */
    static AutoRun retryIfStuck(Callable<AutoRun> run) throws Exception {
        try {
            return run.call();
        } catch (StuckException e) {
            System.out.println(e.getMessage() + ". Trying once more");
        }
        AutoRun secondTry = run.call();
        secondTry.results.setProperty(STUCK_BEFORE, "true");
        return secondTry;
    }

    private static Path stuckLog(Path folder, int number) {
        return folder.resolve("run-" + number + "-stuck.log");
    }

    private static AutoRun runOnce(String auto, String alliance, int number, Path folder)
            throws IOException, InterruptedException {
        Path results = folder.resolve("run-" + number + ".properties");
        Path output = folder.resolve("run-" + number + ".log");
        Files.deleteIfExists(results);

        List<String> command = new ArrayList<>();
        command.add(ProcessHandle.current().info().command().orElseThrow());
        command.addAll(java.lang.management.ManagementFactory.getRuntimeMXBean().getInputArguments());
        command.addAll(List.of("-cp", System.getProperty("java.class.path"), AutoTrial.class.getName()));
        command.addAll(List.of(auto, alliance, Integer.toString(number), folder.toString()));
        // The class path is too long for a Windows command line
        Path arguments = folder.resolve("run-" + number + ".args");
        Files.writeString(
                arguments,
                command.stream()
                        .skip(1)
                        .map(argument -> "\"" + argument.replace("\\", "\\\\") + "\"")
                        .collect(Collectors.joining("\n")));
        Process process = new ProcessBuilder(command.get(0), "@" + arguments)
                .redirectErrorStream(true)
                .redirectOutput(output.toFile())
                .start();
        try {
            if (!process.waitFor(2, TimeUnit.MINUTES)) {
                process.destroyForcibly().waitFor(); // Windows can't move the log while it is still open
                // A run that got its results, but didn't close, is as good as any other
                if (!Files.readString(output, StandardCharsets.ISO_8859_1).contains(AutoTrial.FINISHED)) {
                    Path log = stuckLog(folder, number);
                    Files.move(output, log, StandardCopyOption.REPLACE_EXISTING);
                    throw new StuckException(auto + " run " + number + " got stuck. See " + log);
                }
                System.out.println(auto + " run " + number + " finished, but didn't close by itself");
            }
        } finally {
            process.destroyForcibly();
        }
        if (!Files.exists(results)) {
            String reason = Files.readAllLines(output).stream()
                    .filter(line -> line.contains("Exception"))
                    .findFirst()
                    .orElse("no reason given");
            throw new IllegalStateException(auto + " run " + number + " crashed: " + reason + ". See " + output);
        }
        Files.delete(arguments);
        Properties properties = new Properties();
        try (var in = Files.newBufferedReader(results)) {
            properties.load(in);
        }
        if (Files.readString(output, StandardCharsets.ISO_8859_1).contains(CONFIG_FAILED)) {
            properties.setProperty(SETTINGS_LOST, "true");
        }
        List<double[]> path = Files.readAllLines(folder.resolve("run-" + number + ".csv")).stream()
                .skip(1)
                .map(line -> Arrays.stream(line.split(","))
                        .mapToDouble(Double::parseDouble)
                        .toArray())
                .toList();
        return new AutoRun(number, properties, path);
    }
}
