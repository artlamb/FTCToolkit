package common;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Manages the dual-servo launcher gate mechanism asynchronously on a background thread.
 */
@com.acmerobotics.dashboard.config.Config

public class Gate extends Thread {

    public static double GATE_RIGHT_CLOSED = 0.69;
    public static double GATE_LEFT_CLOSED = 0.33;

    public static double GATE_RIGHT_OPENED = 0.48;
    public static double GATE_LEFT_OPENED = 0.520;

    public static long GATE_WAIT_TIME = 3000; // time in milliseconds for the gate to remain open/close

    private final LinearOpMode opMode;
    private final Servo gateRight;
    private final Servo gateLeft;

    private enum GATE_STATE { IDLE, WAITING }
    private volatile GATE_STATE state = GATE_STATE.IDLE;

    private boolean gateOpen = true;
    private long startTime = 0;
    private long delayMs = 0;

    /**
     * Constructs a new Gate instance and initializes the left and right gate servos from the hardware map.
     *
     * @param opMode The active {@link LinearOpMode} instance.
     */
    public Gate(LinearOpMode opMode) {

        this.setName("Gate");
        this.opMode = opMode;
        gateRight = opMode.hardwareMap.get(Servo.class, Config.GATE_RIGHT);
        gateLeft = opMode.hardwareMap.get(Servo.class, Config.GATE_LEFT);
    }

    /**
     * Controls gate reaction delays asynchronously on a separate thread to avoid blocking caller threads.
     */
    @Override
    public void run() {
        Logger.message("gate thread started for %s", getName());

        while (!opMode.isStarted()) Thread.yield();

        while (opMode.opModeIsActive()) {
            synchronized (this) {
                while (state == GATE_STATE.IDLE && opMode.opModeIsActive()) {
                    try {
                        this.wait(100);
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                        return;
                    }
                }

                if (state == GATE_STATE.WAITING) {
                    long elapsed = System.currentTimeMillis() - startTime;
                    long remaining = delayMs - elapsed;
                    if (remaining <= 0) {
                        state = GATE_STATE.IDLE;
                        set(!gateOpen);
                    } else {
                        try {
                            this.wait(remaining);
                        } catch (InterruptedException e) {
                            Thread.currentThread().interrupt();
                            return;
                        }
                    }
                }
            }
        }
        Logger.message("gate control thread stopped");
    }

    private void set (boolean open) {
        if (open) {
            gateRight.setPosition(GATE_RIGHT_OPENED);
            gateLeft.setPosition(GATE_LEFT_OPENED);
        } else {
            gateRight.setPosition(GATE_RIGHT_CLOSED);
            gateLeft.setPosition(GATE_LEFT_CLOSED);
        }
        gateOpen = open;
    }

    /**
     * Closes the gate mechanism using the default {@link #GATE_WAIT_TIME} reaction delay.
     */
    public void close() {
        close(GATE_WAIT_TIME);
    }

    /**
     * Opens the gate mechanism using the default {@link #GATE_WAIT_TIME} reaction delay.
     */
    public void open() {
        open(GATE_WAIT_TIME);
    }

    /**
     * Closes the gate mechanism immediately and schedules a non-blocking reaction delay.
     *
     * @param delay Duration in milliseconds to wait before the gate action completes.
     */
    public void close(long delay) {
        synchronized (this) {
            Logger.debug("launcher gate close");
            set(false);

            if (delay > 0) {
                this.delayMs = delay;
                this.startTime = System.currentTimeMillis();
                this.state = GATE_STATE.WAITING;
                this.notifyAll();
            } else {
                this.state = GATE_STATE.IDLE;
            }
        }
    }

    /**
     * Opens the gate mechanism immediately and schedules a non-blocking reaction delay.
     *
     * @param delay Duration in milliseconds to wait before the gate action completes.
     */
    public void open(long delay) {
        synchronized (this) {
            Logger.debug("launcher gate open");
            set(true);

            if (delay > 0) {
                this.delayMs = delay;
                this.startTime = System.currentTimeMillis();
                this.state = GATE_STATE.WAITING;
                this.notifyAll();
            } else {
                this.state = GATE_STATE.IDLE;
            }
        }
    }

    /**
     * Checks whether the gate mechanism is currently open.
     *
     * @return {@code true} if the gate is open, {@code false} if closed.
     * @noinspection unused
     */
    public boolean isOpen() {
        return gateOpen;
    }

    /**
     * Checks whether the gate thread is currently waiting for a reaction delay to finish.
     *
     * @return {@code true} if a delay is in progress, {@code false} if idle.
     */
    public boolean isBusy() {
        return state != GATE_STATE.IDLE;
    }

    /**
     * Toggles the gate state: closes the gate if it is currently open, or opens it if closed.
     */
    public void toggle() {
        if (gateOpen) {
            close();
        } else {
            open();
        }
    }
}