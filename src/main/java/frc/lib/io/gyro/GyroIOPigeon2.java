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
import frc.lib.util.Device;
import java.util.Queue;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;

/** IO implementation for Pigeon 2. */
public class GyroIOPigeon2 implements GyroIO {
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
     */
    public GyroIOPigeon2(Device.CAN id, Pigeon2Configuration configuration, PhoenixOdometryThread thread) {
        pigeon = new Pigeon2(id.id(), new CANBus(id.bus()));
        yaw = pigeon.getYaw();
        yawVelocity = pigeon.getAngularVelocityZWorld();
        accelerationX = pigeon.getAccelerationX();
        accelerationY = pigeon.getAccelerationY();
        pitch = pigeon.getPitch();
        roll = pigeon.getRoll();

        pigeon.getConfigurator().apply(configuration);
        pigeon.getConfigurator().setYaw(0.0);
        yaw.setUpdateFrequency(thread.getFrequencyHz());
        pitch.setUpdateFrequency(thread.getFrequencyHz());
        roll.setUpdateFrequency(thread.getFrequencyHz());
        yawVelocity.setUpdateFrequency(50.0);
        pigeon.getAccelerationX().setUpdateFrequency(50.0);
        pigeon.getAccelerationY().setUpdateFrequency(50.0);
        pigeon.optimizeBusUtilization();
        yawTimestampQueue = thread.makeTimestampQueue();
        yawPositionQueue = thread.registerSignal(pigeon.getYaw());
    }

    @Override
    public void updateInputs(GyroIOInputs inputs) {
        inputs.connected = BaseStatusSignal.refreshAll(yaw, yawVelocity, pitch, roll, accelerationX, accelerationY)
                .equals(StatusCode.OK);
        inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
        inputs.yawVelocityRadPerSec = Units.degreesToRadians(yawVelocity.getValueAsDouble());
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
