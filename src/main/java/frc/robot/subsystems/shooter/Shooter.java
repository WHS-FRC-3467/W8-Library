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

package frc.robot.subsystems.shooter;

import frc.lib.statemachine.GoalStateMachine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;

/**
 * The shooter's state machine. It owns no hardware. Each of its states tells the hood and flywheel
 * which goal to be in, so the shooter is always in exactly one named state.
 *
 * <p>Drivers and autos only ever talk to this class, through the command methods at the bottom.
 * They never request mechanism goals directly.
 */
public class Shooter implements Mechanism {
    /** The states the robot can be in. */
    public enum Goal {
        /** Everything stopped and stowed. */
        STOW,
        /** Shoots towards the current goal */
        SHOOT,
        /** Homing the slide */
        HOME
    }

    private final GoalStateMachine<Goal> goals;

    public final Trigger readyToShoot;

    /**
     * Constructs the shoter superstructure.
     *
     * @param flywheel the shooter flywheel
     * @param hood the shooter hood
     */
    public Shooter(ShooterFlywheel flywheel, ShooterHood hood) {
        goals = new GoalStateMachine<>("Shooter", this, Goal.class, Goal.STOW);

        goals.addState(Goal.STOW, () -> {
            flywheel.request(ShooterFlywheel.Goal.IDLE);
            hood.request(ShooterHood.Goal.STOW);
        });

        goals.addState(Goal.SHOOT, () -> {
            flywheel.request(ShooterFlywheel.Goal.SHOOT);
            hood.request(ShooterHood.Goal.SHOOT);
        });

        goals.addState(Goal.HOME, () -> {
            flywheel.request(ShooterFlywheel.Goal.IDLE);
            hood.request(ShooterHood.Goal.HOME);
        });

        goals.start();

        readyToShoot = flywheel.atShootSpeed.and(hood.atShootAngle);
    }

    /**
     * Asks the intake to switch to a goal.
     *
     * @param goal what the intake should do
     */
    public void request(Goal goal) {
        goals.request(goal);
    }
}
