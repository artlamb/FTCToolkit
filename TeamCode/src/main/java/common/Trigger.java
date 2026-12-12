package common;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class Trigger extends Thread {

    private final LinearOpMode opMode;
    private final DcMotorEx trigger;

    private enum TRIGGER_STATE { IDLE, FIRING }
    private volatile TRIGGER_STATE state = TRIGGER_STATE.IDLE;
    private long startTime = 0;

    private double power = 0.3;

    private long timeout = 3000;

    public Trigger(LinearOpMode opMode) {
        this.opMode = opMode;
        this.trigger = opMode.hardwareMap.get(DcMotorEx.class, Config.TRIGGER);
        trigger.setDirection(DcMotorSimple.Direction.REVERSE);
        trigger.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        trigger.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        trigger.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * Control the trigger servo on a separate thread to avoid blocking
     */
    @Override
    public void run() {
        Logger.message("trigger thread started for %s", getName());

        while (!opMode.isStarted()) Thread.yield();

        while (opMode.opModeIsActive()) {
            synchronized (this) {
                while (state == TRIGGER_STATE.IDLE && opMode.opModeIsActive()) {
                    try {
                        this.wait(100);
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                        return;
                    }
                }

                if (state == TRIGGER_STATE.FIRING) {
                    long elapsed = System.currentTimeMillis() - startTime;
                    long remaining = timeout - elapsed;
                    if (remaining <= 0) {
                        trigger.setPower(0.0);
                        state = TRIGGER_STATE.IDLE;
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
        Logger.message("trigger control thread stopped");
    }

    /**
     * Returns true if the trigger servo is active, false otherwise
     */
    public boolean isRunning() {
        return state != TRIGGER_STATE.IDLE;
    }

    /**
     * Toggles the trigger servo on if idle, or off if active
     */
    public void toggle() {
        if (isRunning()) {
            off();
        } else {
            on(0);
        }
    }

    /**
     * Turn the trigger servo off and reset to IDLE
     */
    public void off() {
        synchronized (this) {
            trigger.setPower(0.0);
            state = TRIGGER_STATE.IDLE;
            this.notifyAll();
        }
        Logger.debug("trigger off");
    }

    public void on() {
        on(timeout);
    }

    /**
     * Turn the trigger servo on to start a firing sequence
     */
    public void on(long delay) {
        synchronized (this) {
            trigger.setPower(power);
            if (delay > 0) {
                startTime = System.currentTimeMillis();
                state = TRIGGER_STATE.FIRING;
                this.notifyAll();
            } else {
                state = TRIGGER_STATE.IDLE;
            }
        }
        Logger.debug("trigger on");
    }

    public void reverse() {
        synchronized (this) {
            trigger.setPower(-power);
            startTime = System.currentTimeMillis();
            state = TRIGGER_STATE.FIRING;
            this.notifyAll();
        }
        Logger.debug("trigger on in reverse");
    }

    public void setSpeed (double power) {
        this.power = power;
    }
}