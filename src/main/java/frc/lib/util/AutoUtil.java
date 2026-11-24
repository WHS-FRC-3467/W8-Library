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
package frc.lib.util;

import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;

import java.util.ArrayList;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.stream.Collectors;

public class AutoUtil {
    public class AutoFactory {
        private interface AutoCommand {
            Command getCommand(Function<Pose2d, Command> driveToPoseFunction);
        }

        public class AutoPose implements AutoCommand {
            public Pose2d pose;

            public AutoPose(Pose2d pose) {

                this.pose = pose;
            }

            public Command getCommand(Function<Pose2d, Command> driveToPoseFunction) {
                return driveToPoseFunction.apply(this.pose);
            }
        }

        private ArrayList<AutoCommand> commands = new ArrayList<>();
        private Function<Pose2d, Command> driveToPoseFunction;
        private String name;
        private Optional<AutoFactory> flippedFactory = Optional.empty();

        AutoFactory(boolean flipped, String name) {
            this.name = name;
        }

        AutoFactory(String name) {
            this.name = name;
        }

        public void addPose(Pose2d pose) {
            flippedFactory.ifPresent(f -> {
                f.addPose(pose.times(-1.0));
            });
            this.commands.add(new AutoPose(pose));
        }

        public void addCommand(Command command) {
            this.commands.add(
                    new AutoCommand() {
                        public Command getCommand(Function<Pose2d, Command> driveToPoseFunction) {
                            return command;
                        }
                    });
        }

        public void flip() {
            flippedFactory = Optional.of(new AutoFactory(name + "Flipped"));
            flippedFactory.get().commands =
                    commands.stream()
                            .map(c -> {
                                if (c instanceof AutoPose) {
                                    ((AutoPose) c).pose.times(-1.0);
                                }
                                return c;
                            })
                            .collect(Collectors.toCollection(ArrayList::new));
        }

        public void driveToPoseCommand(Function<Pose2d, Command> drivetoPoseFunction) {
            this.driveToPoseFunction = drivetoPoseFunction;
        }

        public Command getCommand() {
            if (driveToPoseFunction == null) {
                throw new RuntimeException(
                        "Auto named: " + name + ", does not have a driveToPose Command set");
            }
            return Command.sequence(
                            (Command[])
                                    (commands.stream()
                                            .map(c -> c.getCommand(driveToPoseFunction))
                                            .toArray()))
                    .named(name + "Command");
        }
    }

    public AutoFactory newAuto(String name, Consumer<AutoFactory> consumer) {
        AutoFactory factory = new AutoFactory(name);
        consumer.accept(factory);
        return factory;
    }

    private void foo() {
        newAuto(
                "ExampleAuto",
                a -> {
                    a.flip();
                    a.addPose(new Pose2d());
                    a.addCommand((Command.noRequirements(_ -> {})).named("fooCommand"));
                });
    }
}
