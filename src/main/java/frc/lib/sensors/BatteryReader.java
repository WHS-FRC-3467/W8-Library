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

package frc.lib.sensors;

import static org.wpilib.units.Units.Seconds;

import frc.lib.io.serial.PepperC1Protocol;
import frc.lib.io.serial.SerialIO;
import frc.lib.io.serial.SerialInputsAutoLogged;
import frc.lib.util.NdefText;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Time;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * Identifies which battery is in the robot by reading an RFID tag stuck on it with an Eccel Pepper
 * C1 reader. The battery's name is text stored on the tag itself (written with a phone's NFC app),
 * so adding a battery needs no code change.
 *
 * <p>The reader answers one command at a time, so this class sends a command, waits for its answer,
 * then sends the next:
 *
 * <ol>
 *   <li>Stop the reader's own polling, which blocks our commands
 *   <li>Count the tags in range (if none, start over)
 *   <li>If there are several, select the first one
 *   <li>Read its UID, a serial number set at the factory
 *   <li>Read its memory, which holds the name
 *   <li>Turn the radio field off
 * </ol>
 *
 * <p>If an answer doesn't come, it starts over from step 1. That also covers the reader booting
 * slower than the robot, or restarting. Swapping batteries means power-cycling the robot, so once a
 * tag has been read the reader is not asked again.
 *
 * <p>All protocol work happens here, on bytes from {@link SerialIO}. The IO only moves bytes, so in
 * AdvantageKit replay this class re-reads the same logged bytes and gets the same answer.
 *
 * <p>The reader needs its Wi-Fi and Bluetooth turned off in its web interface; robot rules don't
 * allow extra radios.
 */
public class BatteryReader {
    /** How long to wait before looking again when no tag is in range. */
    private static final Time POLL_PERIOD = Seconds.of(0.2);

    /** How long to wait for an answer before starting over. */
    private static final Time REPLY_TIMEOUT = Seconds.of(0.5);

    /** Failed tries at reading the name before settling for just the UID. */
    private static final int MAX_NAME_ATTEMPTS = 5;

    /** First page of an NTAG that users can write to. Pages 0 to 3 hold the UID and settings. */
    private static final int FIRST_USER_PAGE = 4;

    /** Pages to read for the name: 64 bytes, room for about 50 characters. */
    private static final int NAME_PAGES = 16;

    /** Stands for "not waiting for an answer". Not a real command ID. */
    private static final int NOTHING = -1;

    private final String name;
    private final SerialIO io;
    private final SerialInputsAutoLogged inputs = new SerialInputsAutoLogged();
    private final Time readTimeout;

    private final PepperC1Protocol.FrameReader frameReader = new PepperC1Protocol.FrameReader();
    private final Timer sinceStart = new Timer();
    private final Timer sinceLastStep = new Timer();

    /** The command we are waiting for an answer to, or {@link #NOTHING}. */
    private int awaiting = NOTHING;

    private int nameAttempts = 0;
    private int tagCount = 0;
    private boolean readerResponded = false;
    private boolean finished = false;
    private Optional<String> uid = Optional.empty();
    private Optional<String> batteryName = Optional.empty();

    private final Alert notReadAlert;
    private final Alert noNameAlert;

    /**
     * Constructs a BatteryReader.
     *
     * @param name the name to use for logging and alerts
     * @param io the serial port the reader is on
     * @param readTimeout how long after boot to wait for a tag before raising an alert
     */
    public BatteryReader(String name, SerialIO io, Time readTimeout) {
        this.name = name;
        this.io = io;
        this.readTimeout = readTimeout;

        notReadAlert = new Alert(name + "_battery_not_read", "", Level.MEDIUM);
        noNameAlert = new Alert(name + "_battery_no_name", "", Level.MEDIUM);

        sinceStart.start();
        sinceLastStep.start();
    }

    /** Call this method periodically to talk to the reader and log data. */
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs(name, inputs);

        if (!finished) {
            handleReplies();
            restartIfStuck();
        }

        updateAlerts();
        Logger.recordOutput(name + "/ReaderResponded", readerResponded);
        Logger.recordOutput(name + "/TagCount", tagCount);
        Logger.recordOutput(name + "/UID", uid.orElse(""));
        Logger.recordOutput(name + "/BatteryName", batteryName.orElse(""));
    }

    /**
     * The UID of the battery's tag, once one has been read.
     *
     * @return the UID as uppercase hex, or empty if no tag has been read yet
     */
    public Optional<String> getUid() {
        return uid;
    }

    /**
     * The name written on the battery's tag.
     *
     * @return the battery name, or empty if not read yet or the tag has no name on it
     */
    public Optional<String> getBatteryName() {
        return batteryName;
    }

    /**
     * Whether reading is over: we have the UID, and either the name or proof that we can't get one.
     *
     * @return true once {@link #getUid} and {@link #getBatteryName} will no longer change
     */
    public boolean isFinished() {
        return finished;
    }

    /**
     * Closes the serial port and releases the alerts. WPILib 2027 alert IDs must be unique, so a
     * second reader with the same name can only be made after this one is closed.
     */
    public void close() {
        io.close();
        notReadAlert.close();
        noNameAlert.close();
    }

    private void handleReplies() {
        frameReader.add(inputs.received);
        for (Optional<byte[]> body = frameReader.next(); body.isPresent() && !finished; body = frameReader.next()) {
            readerResponded = true;

            // Anything that isn't about the command we just sent is a late answer or a report from
            // the reader's own polling, so it is ignored.
            if (PepperC1Protocol.isAckFor(body.get(), awaiting)) {
                handleSuccess(body.get());
            } else if (PepperC1Protocol.isErrorFor(body.get(), awaiting)) {
                handleFailure();
            }
        }
    }

    /** The reader did what we asked: use its answer and send the next command. */
    private void handleSuccess(byte[] body) {
        switch (awaiting) {
            case PepperC1Protocol.SET_POLLING -> send(PepperC1Protocol.GET_TAG_COUNT);
            case PepperC1Protocol.GET_TAG_COUNT -> {
                tagCount = PepperC1Protocol.parseTagCount(body).orElse(0);
                if (tagCount == 0) {
                    waitForNextPoll();
                } else if (tagCount == 1) {
                    send(PepperC1Protocol.GET_TAG_UID, 0); // tags are numbered from 0
                } else {
                    send(PepperC1Protocol.ACTIVATE_TAG, 0);
                }
            }
            case PepperC1Protocol.ACTIVATE_TAG -> send(PepperC1Protocol.GET_TAG_UID, 0);
            case PepperC1Protocol.GET_TAG_UID -> {
                Optional<String> readUid = PepperC1Protocol.parseTagUid(body);
                if (readUid.isEmpty()) {
                    waitForNextPoll();
                    return;
                }
                uid = readUid;
                send(PepperC1Protocol.READ_PAGES, FIRST_USER_PAGE, NAME_PAGES);
            }
            case PepperC1Protocol.READ_PAGES -> {
                batteryName = PepperC1Protocol.parsePages(body).flatMap(NdefText::parse);
                finish();
            }
            default -> waitForNextPoll();
        }
    }

    /** The reader refused the command, or never answered it. */
    private void handleFailure() {
        if (awaiting == PepperC1Protocol.READ_PAGES) {
            nameAttempts++;
            if (nameAttempts >= MAX_NAME_ATTEMPTS) {
                finish(); // probably a type of tag without NTAG memory; the UID still identifies it
                return;
            }
        }
        waitForNextPoll();
    }

    private void restartIfStuck() {
        if (finished) {
            return;
        }
        if (awaiting != NOTHING && sinceLastStep.hasElapsed(REPLY_TIMEOUT)) {
            handleFailure();
        } else if (awaiting == NOTHING && sinceLastStep.hasElapsed(POLL_PERIOD)) {
            send(PepperC1Protocol.SET_POLLING, 0);
        }
    }

    private void waitForNextPoll() {
        awaiting = NOTHING;
        sinceLastStep.restart();
    }

    private void finish() {
        send(PepperC1Protocol.HALT);
        awaiting = NOTHING;
        finished = true;
    }

    private void send(int... body) {
        byte[] bytes = new byte[body.length];
        for (int i = 0; i < body.length; i++) {
            bytes[i] = (byte) body[i];
        }
        io.write(PepperC1Protocol.encode(bytes));
        awaiting = body[0];
        sinceLastStep.restart();
    }

    private void updateAlerts() {
        if (!inputs.connected) {
            notReadAlert.setText(name + ": RFID reader not plugged in, battery unknown");
        } else if (!readerResponded) {
            notReadAlert.setText(name + ": RFID reader not answering, battery unknown");
        } else {
            notReadAlert.setText(name + ": no battery tag in range of the RFID reader");
        }
        notReadAlert.set(uid.isEmpty() && sinceStart.hasElapsed(readTimeout));

        noNameAlert.setText(name + ": no name could be read from battery tag " + uid.orElse("")
                + ". Write one on it as a text record with a phone NFC app");
        noNameAlert.set(finished && batteryName.isEmpty());
    }
}
