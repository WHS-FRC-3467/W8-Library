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

import java.util.List;
import java.util.Locale;
import java.util.Properties;
import java.util.function.ToDoubleFunction;

/** Turns the results of autos into a web page. */
final class AutoReportHtml {
    /** One run of an auto. The path is the lines of the CSV file that {@link AutoTrial} writes. */
    record Row(int number, Properties results, List<String> problems, List<double[]> path) {
        double get(String name) {
            return Double.parseDouble(results.getProperty(name));
        }
    }

    private static final String STYLE = """
            :root { color-scheme: light dark; --page: #f9f9f7; --card: #fcfcfb; --ink: #0b0b0b; --soft: #52514e;
              --line: #e1e0d9; --field: #c3c2b7; --run: #2a78d6; --guess: #eb6834; }
            @media (prefers-color-scheme: dark) { :root { --page: #0d0d0d; --card: #1a1a19; --ink: #ffffff;
              --soft: #c3c2b7; --line: #2c2c2a; --field: #52514e; --run: #3987e5; --guess: #d95926; } }
            body { font: 15px/1.5 system-ui, sans-serif; background: var(--page); color: var(--ink);
              max-width: 60rem; margin: 2rem auto; padding: 0 1rem; }
            section { background: var(--card); border: 1px solid var(--line); border-radius: 8px;
              padding: 1rem 1.25rem; margin: 1.5rem 0; }
            h1 { font-size: 1.5rem; } h2 { font-size: 1.2rem; margin: 0; } p { color: var(--soft); margin: .25rem 0 1rem; }
            svg { width: 100%; height: auto; } .table { overflow-x: auto; }
            table { border-collapse: collapse; width: 100%; font-variant-numeric: tabular-nums; }
            th, td { text-align: right; padding: .35rem .6rem; border-top: 1px solid var(--line); vertical-align: top; }
            th { color: var(--soft); font-weight: 500; border: 0; } th:last-child, td:last-child { text-align: left; }
            .key { display: inline-block; width: 1.5rem; border-top: 2px solid; vertical-align: middle; margin: 0 .3rem 0 1rem; }
            .key:first-child { margin-left: 0; }
            .field { fill: none; stroke: var(--field); stroke-width: .03; }
            .solid { fill: var(--field); opacity: .6; } .ramp { fill: var(--field); opacity: .25; }
            .run { fill: none; stroke: var(--run); stroke-width: .05; opacity: .75; stroke-linejoin: round; }
            .run:hover { stroke-width: .12; opacity: 1; }
            .guess { fill: none; stroke: var(--guess); stroke-width: .05; stroke-dasharray: .15 .12; }
            .robot { fill: var(--run); fill-opacity: .15; stroke: var(--run); stroke-width: .04; }
            """;

    private AutoReportHtml() {}

    static String page(String alliance, String fault, String sections) {
        return """
                <!DOCTYPE html>
                <html lang="en"><head><meta charset="utf-8"><title>Auto report</title>
                <meta name="viewport" content="width=device-width, initial-scale=1"><style>%s</style></head><body>
                <h1>Autos in the physics simulation</h1>
                <p>%s alliance. The first run starts exactly in place; the others start a few centimeters and about a
                degree off, as after placing the robot by hand.</p>
                <p><strong>Fault: %s</strong></p>
                %s
                </body></html>
                """.formatted(
                STYLE, alliance.charAt(0) + alliance.substring(1).toLowerCase(Locale.ROOT), escape(fault), sections);
    }

    static String section(String auto, List<Row> runs) {
        StringBuilder rows = new StringBuilder();
        for (Row run : runs) {
            double finished = run.get("finishedSeconds");
            rows.append(String.format(
                    Locale.ROOT,
                    "<tr><td>%d<td>%.0f<td>%.0f<td>%s<td>%.2f m<td>%.0f&deg;<td>%s</tr>%n",
                    run.number,
                    run.get("scored"),
                    run.get("held"),
                    Double.isNaN(finished) ? "never" : String.format(Locale.ROOT, "%.1f s", finished),
                    run.get("endPoseError"),
                    run.get("maxTiltDegrees"),
                    run.problems.isEmpty() ? "None" : escape(String.join("; ", run.problems))));
        }
        var scores = runs.stream().mapToDouble(run -> run.get("scored")).summaryStatistics();
        return String.format(
                Locale.ROOT,
                """
                <section><h2>%s</h2>
                <p>Scored %.1f fuel on average, from %.0f to %.0f in %d runs</p>
                %s
                <p><span class="key" style="color:var(--run)"></span>Where the robot really went, every run
                <span class="key" style="color:var(--guess);border-top-style:dashed"></span>Where it thought it was, first run</p>
                <div class="table"><table><tr><th>Run<th>Scored<th>Left in robot<th>Done at<th>Position error at end
                <th>Most tilt<th>Problems</tr>
                %s</table></div></section>
                """,
                escape(auto),
                scores.getAverage(),
                scores.getMin(),
                scores.getMax(),
                runs.size(),
                map(runs),
                rows);
    }

    /** Draws the paths on the field, seen from above. */
    private static String map(List<Row> runs) {
        double length = FieldConstants.FIELD_LENGTH;
        double width = FieldConstants.FIELD_WIDTH;
        StringBuilder svg = new StringBuilder(String.format(
                Locale.ROOT,
                "<svg viewBox=\"%.3f %.3f %.2f %.2f\" role=\"img\" aria-label=\"Paths on the field\">"
                        // Field y goes up, but SVG y goes down
                        + "<g transform=\"scale(1 -1)\">"
                        + "<rect class=\"field\" x=\"%.3f\" y=\"%.3f\" width=\"%.3f\" height=\"%.3f\"/>"
                        + "<path class=\"field\" d=\"M0 %.3fV%.3f\"/>",
                -length / 2.0 - 0.1,
                -width / 2.0 - 0.1,
                length + 0.2,
                width + 0.2,
                -length / 2.0,
                -width / 2.0,
                length,
                width,
                -width / 2.0,
                width / 2.0));
        // The same sizes as in physics/field-2026.xml
        for (double x : new double[] {-3.6475, 3.6475}) {
            svg.append(box("solid", x, 0.0, 0.597, 0.597));
            for (double side : new double[] {-1.0, 1.0}) {
                svg.append(box("ramp", x, side * 1.524, 0.564, 0.927));
                svg.append(box("solid", x, side * 2.597, 0.597, 0.146));
            }
        }
        Row first = runs.get(0);
        for (Row run : runs) {
            svg.append(line("run", run, "Run " + run.number, point -> point[1], point -> point[2]));
        }
        svg.append(line("guess", first, "Where run 1 thought it was", point -> point[4], point -> point[5]));
        for (double[] pose : List.of(first.path.get(0), first.path.get(first.path.size() - 1))) {
            svg.append(String.format(
                    Locale.ROOT,
                    "<g transform=\"translate(%.3f %.3f) rotate(%.1f)\"><path class=\"robot\" "
                            + "d=\"M-.449-.449H.449V.449H-.449ZM.449 0H.2\"/></g>",
                    pose[1],
                    pose[2],
                    Math.toDegrees(pose[3])));
        }
        return svg.append("</g></svg>").toString();
    }

    private static String box(String style, double x, double y, double halfLength, double halfWidth) {
        return String.format(
                Locale.ROOT,
                "<rect class=\"%s\" x=\"%.3f\" y=\"%.3f\" width=\"%.3f\" height=\"%.3f\"/>",
                style,
                x - halfLength,
                y - halfWidth,
                2.0 * halfLength,
                2.0 * halfWidth);
    }

    private static String line(
            String style, Row run, String title, ToDoubleFunction<double[]> x, ToDoubleFunction<double[]> y) {
        StringBuilder points = new StringBuilder();
        for (int i = 0; i < run.path.size(); i += 3) {
            double[] point = run.path.get(i);
            points.append(String.format(Locale.ROOT, "%.2f,%.2f ", x.applyAsDouble(point), y.applyAsDouble(point)));
        }
        return "<polyline class=\"" + style + "\" points=\"" + points + "\"><title>" + title + "</title></polyline>";
    }

    private static String escape(String text) {
        return text.replace("&", "&amp;").replace("<", "&lt;");
    }
}
