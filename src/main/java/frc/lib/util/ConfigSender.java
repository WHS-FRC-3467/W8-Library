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

import com.ctre.phoenix6.StatusCode;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.Supplier;
import java.util.logging.Level;
import java.util.logging.Logger;
import org.wpilib.util.Alert;

/**
 * Sends the config of a CTRE device in the background until the device accepts it, and shows an alert
 * when that takes more than a few tries.
 */
public class ConfigSender {
    private static final Logger LOGGER = Logger.getLogger(ConfigSender.class.getName());

    /** How long to wait before sending a config again that wasn't accepted. */
    private static final double RETRY_SECONDS = 1.0;

    private final String name;
    private final CANUpdateThread thread;
    private final Supplier<StatusCode> action;
    private final Alert alert;
    private final AtomicBoolean retrying = new AtomicBoolean();
    private volatile boolean missing = false; // After several tries

    /**
     * Creates a sender. It sends nothing until {@link #send}.
     *
     * @param name of the device, for the alert and the log
     * @param consequence what may be wrong without the config, as a sentence for the alert
     * @param thread to send it on. Nothing is sent anymore once it is closed
     * @param action sends the newest config. It runs again and again, so it must not do anything else
     */
    public ConfigSender(String name, String consequence, CANUpdateThread thread, Supplier<StatusCode> action) {
        this.name = name;
        this.thread = thread;
        this.action = action;
        alert = AlertUtil.create(
                "config_missing_" + name,
                name + " hasn't accepted its settings! " + consequence + " Still trying.",
                Alert.Level.HIGH);
    }

    /** Sends the config, and keeps trying if the device doesn't accept it. */
    public void send() {
        thread.ctreCheckErrorAndRetry(this::trySending).exceptionally(ex -> {
            keepTrying(ex);
            return null;
        });
    }

    private StatusCode trySending() {
        StatusCode status = action.get();
        if (status.isOK()) {
            missing = false;
        }
        return status;
    }

    /**
     * Keeps sending the config until it works. {@link #send} does this by itself. Use it when part of
     * the config was sent in another way, and that failed.
     *
     * @param ex what went wrong
     */
    public void keepTrying(Throwable ex) {
        missing = true;
        if (retrying.compareAndSet(false, true)) {
            LOGGER.log(Level.SEVERE, name + " didn't accept its config. Still trying. " + ex, ex);
            thread.runLater(RETRY_SECONDS, this::retry);
        }
    }

    private void retry() {
        if (trySending().isOK()) {
            retrying.set(false);
            LOGGER.info(name + " accepted its config after all");
        } else {
            thread.runLater(RETRY_SECONDS, this::retry);
        }
    }

    /** Shows or hides the alert. Call this every loop. */
    public void updateAlert() {
        alert.set(missing);
    }
}
