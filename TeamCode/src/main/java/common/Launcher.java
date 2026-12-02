package common;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@com.acmerobotics.dashboard.config.Config

public class Launcher extends Thread {

    public static PIDFCoefficients coefficients = new PIDFCoefficients(40, 1, 0, 0);
    public static PIDFCoefficients coefficientsRight = new PIDFCoefficients(40, 1, 0, 0);

    public static int    TOLERANCE = 1;                         // velocity tolerance of the motors spin up

    private enum LAUNCHER_STATE {IDLE, FIRE, FIRE_ALL }
    private LAUNCHER_STATE state = LAUNCHER_STATE.IDLE;

    protected final double VELOCITY_MULTIPLIER = 20;

    private final Gate gate;
    private final DcMotorEx motor;

    LinearOpMode opMode;
    private double speed = 28;
    private double idleSpeed = 27;
    private double velocity;
    private boolean running = false;
    private boolean idling = false;

    private long velocityCheckTime;
    private long startTime;

    public Launcher(LinearOpMode opMode) {

        this.opMode = opMode;

        motor = opMode.hardwareMap.get(DcMotorEx.class, Config.LAUNCHER);

        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // adjust the PID coefficients of the launcher motors so the motors spin at the desired speed faster
        // and more accurately.
        Logger.debug("pid coefficients: left %s", coefficients.toString());
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, coefficients);

        gate = new Gate(opMode);

        this.setName("launcher");
    }

    /**
     * Control the launcher on a separate thread to avoid blocking
     */
    public void run() {

        Logger.message("launcher thread started for %s", this.getName());

        while (!opMode.isStarted()) Thread.yield();

        while (opMode.opModeIsActive()) {
            synchronized (this) {
                switch (state) {
                    case IDLE:
                        Thread.yield();
                        break;
                    case FIRE:
                        fireOne();
                        state = LAUNCHER_STATE.IDLE;
                        break;
                    case FIRE_ALL:
                        fireAll();
                        state = LAUNCHER_STATE.IDLE;
                }
            }
        }
        Logger.message("launcher control thread stopped");
    }

    /**
     * Turn the launcher on, if the launcher is already on change the speed of the launcher motors
     */
    public void runLauncher() {
        if (!Debug.launcher()) {
            Logger.message("launcher disabled");
            return;
        }

        Logger.message("launcher running");
        setVelocity(speed);
        startTime = System.currentTimeMillis();
    }

    /**
     * Stop the launcher motors
     */
    public void stopLauncher () {
        Logger.message("launcher stop");
        if (state != LAUNCHER_STATE.IDLE) {
            interruptAction();
        }
        setVelocity(0);
    }

    public void idleLauncher() {
        synchronized (this) {
            Logger.message("launcher idling");
            if (running) {
                setVelocity(idleSpeed);
            }
        }
    }

    public void fireLauncher() {
        Logger.message("launcher fire");
        synchronized (this) {
            if (state == LAUNCHER_STATE.IDLE) {
                state = LAUNCHER_STATE.FIRE;
            }
        }
    }

    public void fireAllArtifacts() {
        Logger.message("launcher fire all");
        synchronized (this) {
            if (state == LAUNCHER_STATE.IDLE) {
                state = LAUNCHER_STATE.FIRE_ALL;
            }
        }
    }

    public void setSpeed(double speed) {
        synchronized (this) {
            this.speed = speed;
            if (running) {
                setVelocity(speed);
            }
            Logger.message("launcher speed set to %f  velocity set to %f", speed, velocity);
        }
    }


    public void setIdleSpeed(double speed) {
        this.idleSpeed = speed;
    }

    private void setVelocity(double speed) {
        velocity = VELOCITY_MULTIPLIER * speed;
        motor.setVelocity(velocity);
        running = (velocity != 0);
        idling = (speed == idleSpeed);
    }


    private void fire() {

        if (! Debug.launcher()) {
            Logger.message("launcher disabled");
            return;
        }

        long timeout = 3000;
        long startTime = System.currentTimeMillis();

        // wait for the motors to spin up to the desired speed.
        long spinUpStart = System.currentTimeMillis();
        while (true) {
            double currentVelocity = motor.getVelocity();
            int velocityError = (int)((velocity - currentVelocity) / VELOCITY_MULTIPLIER);
            if (velocityError <= TOLERANCE) {
                Logger.info("launcher spin up complete after %d ms   velocity: %.0f  error: %.0f %d",
                        System.currentTimeMillis() - spinUpStart, velocity, velocityError);
                break;
            }

            if (System.currentTimeMillis() - startTime >= timeout)  {
                Logger.warning("launcher spin up timed out after %d ms", timeout);
                break;
            }

            Logger.verbose("time: %6d ms  delta velocity: %5.0f  current: %5.2f  right: %5.2f",
                    System.currentTimeMillis() - spinUpStart, velocity - currentVelocity, motor.getCurrent(CurrentUnit.AMPS));
            Thread.yield();
        }

        gate.open();

        Logger.info("fire complete after %d ms", System.currentTimeMillis() - startTime);
    }

    private void fireOne() {
        long startTime = System.currentTimeMillis();
        setVelocity(speed);
        fire();
        Logger.info("fire one complete after %d ms", System.currentTimeMillis() - startTime);
    }

    private void fireAll() {
        long startTime = System.currentTimeMillis();
        setVelocity(speed);
        for (int i = 0; i < 3; i++) {
            fire();
        }
        //setVelocity(idleSpeed);   // todo determine current draw
        Logger.info("fire all complete after %d ms", System.currentTimeMillis() - startTime);
    }


    public void gateClose() {
        gate.close();
    }

    public void gateOpen() {
        gate.open();
    }

    public void gateClose(long delay) {
        gate.close(delay);
    }

    public void gateOpen(long delay) {
        gate.open(delay);
    }

    /**
     * Check if the gate is open
     *
     * @return true if the gate is open
     * @noinspection unused
     */
    public boolean gateIsOpen() {
        return gate.isOpen();
    }

    public void gateToggle() {
        gate.toggle();
    }

    public boolean isBusy() {
        return state != LAUNCHER_STATE.IDLE;
    }

    public boolean isRunning() {
        return running;
    }

    /**
     * Check if the launcher is idling
     * @return true if the launcher is idling
     * @noinspection unused
     */
    public boolean isIdling() {
        return idling;
    }

    private void interruptAction () {
        if (state != LAUNCHER_STATE.IDLE) {
            setVelocity(0);
            state = LAUNCHER_STATE.IDLE;
        }
    }

    /**
     * Check the velocity of the launcher motors every 0.5 seconds
     *
     * @noinspection unused
     */
    private void checkVelocity () {
        if (running) {
            // check the velocity of the launcher motors every 0.5 seconds
            if (System.currentTimeMillis() - velocityCheckTime >= 500) {
                velocityCheckTime = System.currentTimeMillis();
                double velocity = Math.abs(motor.getVelocity());
                double current = motor.getCurrent(CurrentUnit.MILLIAMPS);
                Logger.message("velocity: %5.0f  current: %5.0f   time: %d",
                        velocity, current, System.currentTimeMillis() - startTime);
            }
        }
    }
}
