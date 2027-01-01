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

package frc.lib.io.gyro;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import frc.lib.swerve.PhoenixOdometryThread;
import frc.lib.util.CANUpdateThread;
import frc.lib.util.ConfigSender;
import frc.lib.util.Device;
import java.util.Queue;
import java.util.function.Supplier;
import java.util.logging.Level;
import java.util.logging.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;

/** IO implementation for Pigeon 2. */
public class GyroIOPigeon2 implements GyroIO {
    private static final Logger LOGGER = Logger.getLogger(GyroIOPigeon2.class.getName());

    private final CANUpdateThread updateThread = new CANUpdateThread();
    private final ConfigSender configSender;
    private final Pigeon2 pigeon;
    private final StatusSignal<Angle> yaw;
    private final Queue<Double> yawPositionQueue;
    private final Queue<Double> yawTimestampQueue;
    private final StatusSignal<AngularVelocity> yawVelocity;
    private final StatusSignal<LinearAcceleration> accelerationX;
    private final StatusSignal<LinearAcceleration> accelerationY;
    private final StatusSignal<Angle> pitch;
    private final StatusSignal<Angle> roll;

    /**
     * Constructs a new GyroIOPigeon2 instance and configures the Pigeon 2 gyro.
     *
     * @param id the Pigeon's CAN ID and bus
     * @param configuration the configuration to apply
     * @param thread the odometry thread to sample yaw through; its rate is used for the angle
     *     signals
     * @param loopFrequencyHz the update rate for the signals read once per robot loop
     */
    public GyroIOPigeon2(
            Device.CAN id, Pigeon2Configuration configuration, PhoenixOdometryThread thread, double loopFrequencyHz) {
        pigeon = new Pigeon2(id.id(), new CANBus(id.bus()));
        yaw = pigeon.getYaw();
        yawVelocity = pigeon.getAngularVelocityZWorld();
        accelerationX = pigeon.getAccelerationX();
        accelerationY = pigeon.getAccelerationY();
        pitch = pigeon.getPitch();
        roll = pigeon.getRoll();

        // Every call below blocks until the Pigeon answers or times out, so they all run in order
        // on the config thread to keep a missing device from stalling robot startup
        Pigeon2Configuration config = configuration.clone(); // It can be sent much later
        configSender = new ConfigSender(
                "Pigeon " + id.id() + " on " + id.bus(),
                "Its angles may be wrong.",
                updateThread,
                () -> sendConfig(config));
        configSender.send();
        // Not tried again later, because that would turn the robot's heading while it drives
        queue(() -> pigeon.getConfigurator().setYaw(0.0));
        queue(() -> BaseStatusSignal.setUpdateFrequencyForAll(thread.getFrequencyHz(), yaw, pitch, roll));
        queue(() ->
                BaseStatusSignal.setUpdateFrequencyForAll(loopFrequencyHz, yawVelocity, accelerationX, accelerationY));
        queue(() -> pigeon.optimizeBusUtilization());
        yawTimestampQueue = thread.makeTimestampQueue();
        yawPositionQueue = thread.registerSignal(pigeon.getYaw());
    }

    /** Sends the config once. Tests replace this to make it fail. */
    StatusCode sendConfig(Pigeon2Configuration config) {
        return pigeon.getConfigurator().apply(config);
    }

    private void queue(Supplier<StatusCode> action) {
        updateThread.ctreCheckErrorAndRetry(action).exceptionally(ex -> {
            LOGGER.log(Level.SEVERE, ex.toString(), ex);
            return null;
        });
    }

    @Override
    public void updateInputs(GyroIOInputs inputs) {
        configSender.updateAlert();
        inputs.connected = BaseStatusSignal.refreshAll(yaw, yawVelocity, pitch, roll, accelerationX, accelerationY)
                .equals(StatusCode.OK);
        inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
        inputs.yawVelocityRadPerSec = UnitConversions.degreesToRadians(yawVelocity.getValueAsDouble());
        inputs.pitchPosition = Rotation2d.fromDegrees(pitch.getValueAsDouble());
        inputs.rollPosition = Rotation2d.fromDegrees(roll.getValueAsDouble());

        inputs.odometryYawTimestamps =
                yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
        inputs.odometryYawPositions = yawPositionQueue.stream()
                .map((Double value) -> Rotation2d.fromDegrees(value))
                .toArray(Rotation2d[]::new);
        yawTimestampQueue.clear();
        yawPositionQueue.clear();
        inputs.xAcceleration = accelerationX.getValue();
        inputs.yAcceleration = accelerationY.getValue();
    }
}
