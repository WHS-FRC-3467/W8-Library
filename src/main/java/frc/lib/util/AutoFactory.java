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

import java.util.ArrayList;
import java.util.Optional;
import java.util.function.Function;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.units.measure.Time;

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

            int flipAllience = MatchState.getAlliance().map(a -> a.ordinal()).orElse(0);
            this.pose = new Pose2d(this.pose.getX() * -flipAllience, this.pose.getY(), this.pose.getRotation());
            return driveToPoseFunction.apply(this.pose);
        }
    }

    private ArrayList<AutoCommand> commands = new ArrayList<>();
    private Function<Pose2d, Command> driveToPoseFunction = null;
    private String name;
    private Optional<AutoFactory> flippedFactory = Optional.empty();

    /**
     * Creates a new AutoFactory
     *
     * @param name the name of the auto
     */
    public AutoFactory(String name) {
        this.name = name;
    }

    /**
     * Adds a new pose to the auto
     *
     * @param pose The pose supplied to the DriveToPose
     */
    public void addPose(Pose2d pose) {
        flippedFactory.ifPresent(f -> {
            f.addPose(translatePose(pose, true));
        });
        this.commands.add(new AutoPose(pose));
        nameDirection();
    }

    /**
     * Adds a new commnand to the list
     *
     * @param command The command to add
     */
    public void addCommand(Command command) {
        this.commands.add(new AutoCommand() {
            public Command getCommand(Function<Pose2d, Command> driveToPoseFunction) {
                return command;
            }
        });
    }

    /**
     * Runs a command asynchronously after a certain duration
     *
     * @param time The duration before the command is run
     * @param command the command to add
     */
    public void addDelayedCommand(Time time, Command command) {
        addCommand(Command.noRequirements(c -> {
                    c.fork(Command.sequence(Command.waitFor(time).named(this.name + command.name() + "Wait"), command)
                            .named(this.name + command.name() + "WaitSequence"));
                })
                .named(this.name + command.name()));
    }

    /** Changes the name and the flipped name based upon the starting position of the robot */
    private void nameDirection() {
        if (this.commands.size() < 1 || flippedFactory.isEmpty() || name.contains("Left") || name.contains("Right"))
            return;
        for (var command : commands) {
            if (command instanceof AutoPose pose) {
                if (pose.pose.getX() < 0.0) {
                    name += "Left";
                    flippedFactory.get().name += "Right";
                } else {
                    name += "Right";
                    flippedFactory.get().name += "Left";
                }
                break;
            }
        }
    }

    /**
     * Translates a pose relative to the alliance station
     * @param pose Input pose
     * @param flip Wether or not the pose is flipped left or right
     * @return Output pose
     */
    public Pose2d translatePose(Pose2d pose, boolean flip) {

        Rotation2d rotate = MatchState.getAlliance()
                .map(s -> s == Alliance.BLUE ? Rotation2d.k180deg : Rotation2d.ZERO)
                .orElse(Rotation2d.ZERO);

        return new Pose2d(
                        pose.getX(),
                        (flip ? -1 : 1) * pose.getY(),
                        flip ? pose.getRotation().plus(pose.getRotation().times(-2.0)) : pose.getRotation())
                .rotateAround(Translation2d.ZERO, rotate);
    }

    /**
     * Creates a new AutoFactory which has the same target poses as the parent Only flipped across
     * the Y axis
     */
    public void flip() {

        flippedFactory = Optional.of(new AutoFactory(name));
        flippedFactory.get().driveToPoseFunction = driveToPoseFunction;
        flippedFactory.get().commands = commands.stream()
                .map(c -> {
                    if (c instanceof AutoPose autoPose) {
                        c = new AutoPose(translatePose(autoPose.pose, true));
                    }
                    return c;
                })
                .collect(Collectors.toCollection(ArrayList::new));
        nameDirection();
    }

    /**
     * Supplys the factory with a drive to pose command which will be run with every single goal
     * pose in the auto
     *
     * @param drivetoPoseFunction The function pointer which supplys a DriveToPose Command
     */
    public void driveToPoseCommand(Function<Pose2d, Command> drivetoPoseFunction) {
        this.driveToPoseFunction = drivetoPoseFunction;
        flippedFactory.ifPresent(f -> f.driveToPoseFunction = drivetoPoseFunction);
    }

    /**
     * Steps through every goal pose and command and adds each to a sequential command
     *
     * @return The Command sequence
     */
    public Command getCommand() {
        if (driveToPoseFunction == null) {
            throw new IllegalStateException("Auto named: " + name + ", does not have a driveToPose Command set");
        }
        return Command.sequence((Command[]) (commands.stream()
                        .map(c -> c.getCommand(driveToPoseFunction))
                        .toArray(Command[]::new)))
                .named(name + "Command");
    }

    /**
     * Adds the factory to a Key Value pair networktables structure
     *
     * @param select The NT selectable which selects an AutoFactory
     */
    public void addSelectable(Selectable<AutoFactory> select) {
        select.add(name, this);
        flippedFactory.ifPresent(f -> f.addSelectable(select));
    }

    /** Adds the auto to a preview field */
    public void addPath(Field2d field) {
        field.getRobotObject()
                .setPoses(((Stream<AutoCommand>) (commands.stream().filter(f -> {
                            return f instanceof AutoPose;
                        })))
                        .map(f -> {
                            Pose2d pose = ((AutoPose) f).pose;
                            return translatePose(pose, false);
                        })
                        .toList());
    }
}
