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

package frc.robot.subsystems.superstructure;

import frc.lib.statemachine.GoalStateMachine;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.tower.Tower;
import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;

/**
 * The robot-level state machine. It owns no hardware. Each of its states tells every mechanism
 * which goal to be in, so the whole robot is always in exactly one named state.
 *
 * <p>Drivers and autos only ever talk to this class, through the command methods at the bottom.
 * They never request mechanism goals directly.
 *
 * <p>The drivetrain is not part of this state machine. It keeps its own commands.
 */
public class Superstructure implements Mechanism {
    /** The states the robot can be in. */
    public enum Goal {
        /** Everything stopped and stowed. */
        STOW,
        /** Intake out but otherwise stowed */
        INTAKE_EXTEND,
        /** Intake out and collecting. */
        INTAKE,
        /** Flywheel spinning up and hood rising. Switches to SHOOT by itself once both are ready. */
        AIM,
        /** Feeding game pieces into the spinning flywheel. */
        SHOOT,
        /** Everything running backwards to clear a jam. */
        EJECT,
        /** Slowly move all subsystems to their homing position, zero them on state exit */
        HOME,
    }

    private final GoalStateMachine<Goal> goals;

    /** True when the flywheel and hood are both ready for a shot. */
    public final Trigger readyToShoot;

    /** True while game pieces are being fed into the flywheel. */
    public final Trigger isShooting;

    /**
     * Constructs the superstructure.
     *
     * @param intake the intake superstructure
     * @param indexer the indexer
     * @param tower the tower
     * @param shooter the shooter
     */
    public Superstructure(Intake intake, Indexer indexer, Tower tower, Shooter shooter) {
        readyToShoot = shooter.readyToShoot;

        goals = new GoalStateMachine<>("Superstructure", this, Goal.class, Goal.STOW);

        goals.addState(Goal.STOW, () -> {
            intake.request(Intake.Goal.STOW);
            indexer.request(Indexer.Goal.STOP);
            tower.request(Tower.Goal.STOP);
            shooter.request(Shooter.Goal.STOW);
        });

        goals.addState(Goal.INTAKE_EXTEND, () -> {
            intake.request(Intake.Goal.EXTEND);
            indexer.request(Indexer.Goal.STOP);
            tower.request(Tower.Goal.STOP);
            shooter.request(Shooter.Goal.STOW);
        });

        goals.addState(Goal.INTAKE, () -> {
            intake.request(Intake.Goal.INTAKE);
            indexer.request(Indexer.Goal.STOP);
            tower.request(Tower.Goal.STOP);
            shooter.request(Shooter.Goal.STOW);
        });

        goals.addState(Goal.AIM, () -> {
            intake.request(Intake.Goal.STOW);
            indexer.request(Indexer.Goal.STOP);
            tower.request(Tower.Goal.STOP);
            shooter.request(Shooter.Goal.SHOOT);
        });

        goals.addState(Goal.SHOOT, () -> {
            intake.request(Intake.Goal.STOW);
            shooter.request(Shooter.Goal.SHOOT);
            indexer.request(Indexer.Goal.FEED);
            tower.request(Tower.Goal.FEED);
        });

        goals.addState(Goal.EJECT, () -> {
            intake.request(Intake.Goal.EJECT);
            shooter.request(Shooter.Goal.STOW);
            indexer.request(Indexer.Goal.EJECT);
            tower.request(Tower.Goal.EJECT);
        });

        goals.addState(Goal.HOME, () -> {
            intake.request(Intake.Goal.HOME);
            shooter.request(Shooter.Goal.HOME);
            indexer.request(Indexer.Goal.STOP);
            tower.request(Tower.Goal.STOP);
        });

        // The only way into SHOOT: the robot must be aiming and the shooter must be ready.
        goals.addTransition(Goal.AIM, Goal.SHOOT, shooter.readyToShoot);

        goals.start();

        isShooting = goals.is(Goal.SHOOT);
    }

    /**
     * Gets the state the robot is in.
     *
     * @return the active state
     */
    public Goal getState() {
        return goals.getActive();
    }

    /**
     * Creates a command that stops and stows everything.
     *
     * @return a command that finishes immediately
     */
    public Command stow() {
        return goals.requestCommand(Goal.STOW);
    }

    /**
     * Creates a command that intakes while it runs. Meant for {@code whileTrue}. When canceled the
     * intake stays extended, unless another state was requested in the meantime.
     *
     * @return a command that runs until canceled
     */
    public Command intake() {
        return held("Intake", Goal.INTAKE, Goal.INTAKE_EXTEND, Goal.INTAKE);
    }

    /**
     * Creates a command that takes a shot while it runs. Meant for {@code whileTrue}. The robot
     * aims first, then shoots by itself once the shooter is ready. When canceled it stows, unless
     * another state was requested in the meantime.
     *
     * @return a command that runs until canceled
     */
    public Command score() {
        return held("Score", Goal.AIM, Goal.STOW, Goal.AIM, Goal.SHOOT);
    }

    /**
     * Creates a command that ejects while it runs. Meant for {@code whileTrue}. When canceled it
     * stows, unless another state was requested in the meantime.
     *
     * @return a command that runs until canceled
     */
    public Command eject() {
        return held("Eject", Goal.EJECT, Goal.STOW, Goal.EJECT);
    }

    /**
     * Creates a command that moves mechanisms to their homing positions, while idling/stowing all
     * others, for as long as it runs. Meant for {@code whileTrue}. When canceled it stows, unless
     * another state was requested in the meantime.
     *
     * @return a command that runs until canceled
     */
    public Command home() {
        return held("Home", Goal.HOME, Goal.STOW, Goal.HOME);
    }

    /**
     * Makes a command that requests {@code goal} and holds it until canceled. On cancel it requests
     * {@code release}, but only if the robot is still in one of the {@code owned} states. If
     * something else was requested since (another button, an auto transition out of the owned
     * states), the cancel leaves that state alone.
     */
    private Command held(String name, Goal goal, Goal release, Goal... owned) {
        List<Goal> ownedGoals = List.of(owned);
        return Command.noRequirements(c -> {
                    goals.request(goal);
                    c.park();
                })
                .whenCanceled(() -> {
                    if (ownedGoals.contains(getState())) {
                        goals.request(release);
                    }
                })
                .named("Superstructure " + name);
    }
}
