package competition;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import common.Alliance;
import common.Config;
import common.Drive;
import common.DriveControl;
import common.DriveGamepad;
import common.Floodgate;
import common.Gate;
import common.Intake;
import common.Logger;
import common.Trigger;
import utils.Increment;
import utils.Pose;

@TeleOp(name="BioBuzz TeleOp", group="Competition")
@SuppressLint("DefaultLocale")
//@Disabled
@com.acmerobotics.dashboard.config.Config

public class BioBuzzTeleOp extends LinearOpMode {

    double intakeSpeed = 0.6;
    double triggerSpeed = 0.3;
    public static double launcherSpeed = 78;
    public static double idleSpeed = 78;
    //public static PIDFCoefficients coefficientsLeft  = new PIDFCoefficients(50, 0, 0, 14.5);
    public static PIDFCoefficients pidfLauncher  = new PIDFCoefficients(40, 1, 0, 0);

    //private Launcher launcher;
    Floodgate floodgate;

    Increment speedIncrement;
    Increment intakeSpeedIncrement;
    Increment triggerSpeedIncrement;

    private double speed = launcherSpeed;
    boolean running = false;
    boolean idling = false;
    boolean speedChanged = false;

    private double lastError = 0;
    private long   leftTime = 0;
    private long   spinUpStartTime;


    DriveControl driveControl;
    DriveGamepad driveGamepad;

    private DcMotorEx motor;
    private Intake intake;

    private Trigger trigger;

    private Gate gate;

    Telemetry.Item speedMsg;
    Telemetry.Item intakeSpeedMsg;
    Telemetry.Item triggerSpeedMsg;
    boolean customSpeed = true;

    @Override
    public void runOpMode() {
        try {
            initialize();

            waitForStart();

            while (opModeIsActive()) {
                handleGamepad();
                update();
            }

        } catch (Exception e) {
            Logger.error(e, "Error");
        }
    }

    private void initialize() {
        motor = hardwareMap.get(DcMotorEx.class, Config.LAUNCHER);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intake = new Intake(this);
        intake.setSpeed(intakeSpeed);

        Drive drive = new Drive(this);

        driveControl = new DriveControl(this, drive);
        //driveControl.reset();
        driveControl.start();

        driveGamepad = new DriveGamepad(this, driveControl);
        driveGamepad.start();
        driveGamepad.setCallback(this::lineUpWithGoal);

        trigger = new Trigger(this);
        trigger.start();
        trigger.setSpeed(triggerSpeed);

        gate = new Gate(this);
        gate.start();
        gate.close(0);

        speedIncrement = new Increment(1, 2, 3);
        intakeSpeedIncrement = new Increment(0.01, 0.02, 0.03);
        triggerSpeedIncrement = new Increment(0.01, 0.02, 0.03);

        speedMsg = telemetry.addData("Motor speed", 0);
        intakeSpeedMsg = telemetry.addData("Intake speed", 0);
        triggerSpeedMsg = telemetry.addData("Trigger speed", 0);

        displayLauncherSpeed();
        displayIntakeSpeed();
        displayTriggerSpeed();

        telemetry.addData("\nControls", "\n" +
                "  a - start / stop launcher motors\n" +
                "  x - reverse everything\n" +
                "  y - toggle intake\n" +
                "  right trigger - fire pollen\n" +
                "  left bumper - decrease motor speed\n" +
                "  right bumper - increase motor speed\n" +
                "  dpad down - decrease intake speed\n" +
                "  dpad up  - increase intake speed\n" +
                "  dpad left - decrease trigger speed\n" +
                "  dpad right  - increase trigger speed\n" +
                "\n");
        telemetry.update();
    }

    private void handleGamepad() throws InterruptedException {
        Gamepad gamepad = gamepad2;

        if (gamepad.aWasPressed()) {
            // Start the launcher motor
            runLauncher(! running, launcherSpeed);

        } else if (gamepad.bWasPressed()) {
            // Stop the launcher motor
            //runLauncher(true, (idling ? runSpeed : idleSpeed));
            //idling = ! idling;

            // Reverse everything for 2 seconds
        } else if (gamepad.xWasPressed()) {
            intake.off();
            trigger.off();
            runLauncher(false, 0);

            intake.reverse();
            trigger.reverse();
            runLauncher(true, -20);
            Thread.sleep(2000);

            runLauncher(true, 0);
            trigger.off();
            intake.on();

            //running = ! running;

            // Change the PID coefficients of the launcher motors
            //} else if (gamepad.yWasPressed()) {
            //    setPID();

        } else if (gamepad.yWasPressed()) {
            intake.toggle();

        } else if (gamepad.left_trigger > 0) {
            // Pull the trigger and release if after a predetermined number of milliseconds
            trigger.on();
            gate.open();
            while (gamepad.left_trigger > 0) {
                Thread.yield();
            }

        } else if (gamepad.right_trigger > 0) {
            // Open the gate for as long as the trigger is held.
            trigger.on(0);
            gate.open(0);
            while (gamepad.right_trigger > 0) {
                Thread.yield();
            }
            trigger.off();
            gate.close(0);

        } else if (gamepad.left_bumper) {
            // decrease motor speed
            speedIncrement.reset();
            while (gamepad.left_bumper) {
                speed = Math.max(speed - speedIncrement.get(), 0);
                displayLauncherSpeed();
                telemetry.update();
                updateSpeed(speed);
            }

        } else if (gamepad.right_bumper) {
            // increase the motor speed
            speedIncrement.reset();
            while (gamepad.right_bumper) {
                speed = Math.min(speed + speedIncrement.get(), 120);
                displayLauncherSpeed();
                telemetry.update();
            }
            updateSpeed(speed);

        } else if (gamepad.dpad_down) {
            // decrease to intake motor speed
            intakeSpeedIncrement.reset();
            while (gamepad.dpad_down) {
                intakeSpeed = Math.max(intakeSpeed - intakeSpeedIncrement.get(), 0.3);
                intake.setSpeed(intakeSpeed);
                displayIntakeSpeed();
                telemetry.update();
            }

        } else if (gamepad.dpad_up) {
            // increase to intake motor speed
            intakeSpeedIncrement.reset();
            while (gamepad.dpad_up) {
                intakeSpeed = Math.min(intakeSpeed + intakeSpeedIncrement.get(), 0.9);
                intake.setSpeed(intakeSpeed);
                displayIntakeSpeed();
                telemetry.update();
            }

        } else if (gamepad.dpad_left) {
            // decrease to trigger motor speed
            triggerSpeedIncrement.reset();
            while (gamepad.dpad_left) {
                triggerSpeed = Math.max(triggerSpeed - triggerSpeedIncrement.get(), 0.1);
                trigger.setSpeed(triggerSpeed);
                displayTriggerSpeed();
                telemetry.update();
            }

        } else if (gamepad.dpad_right) {
            // increase to trigger motor speed
            triggerSpeedIncrement.reset();
            while (gamepad.dpad_right) {
                triggerSpeed = Math.min(triggerSpeed + triggerSpeedIncrement.get(), 0.9);
                trigger.setSpeed(triggerSpeed);
                displayTriggerSpeed();
                telemetry.update();
            }
        }
    }

    private void updateSpeed(double speed) {

        double VELOCITY_MULTIPLIER = 20;
        double velocity = VELOCITY_MULTIPLIER * speed;
        motor.setVelocity(velocity);

        Logger.message("launcher speed set to %f  velocity set to %f", speed, velocity);
        //launcher.setSpeed(speed);

        running = speed != 0;
        spinUpStartTime = System.currentTimeMillis();
        speedChanged = true;
        this.speed = speed;
    }

    private void update() {
        if (running) {
            double VELOCITY_MULTIPLIER = 20;
            double velocity = VELOCITY_MULTIPLIER * speed;
            double motorVelocity = motor.getVelocity();

            double leftError = (velocity - motorVelocity) / VELOCITY_MULTIPLIER;

            long time = System.currentTimeMillis();

            if (speedChanged) {
                if (Math.abs(leftError) <= 1) {
                    Logger.info("launcher spin up complete after %d ms", time - spinUpStartTime);
                    speedChanged = false;
                }
            }

            if (leftError != lastError) {
                String stable = "";
                if (leftError != lastError) {
                    stable = String.format("%6d ms", time - leftTime);
                    leftTime = time;
                }

                double leftCurrent = motor.getCurrent(CurrentUnit.AMPS);

                Logger.verbose("spin up: %6d ms  stable: %10s  delta velocity : %5.0f  current:  %5.2f  ",
                        time - spinUpStartTime,
                        stable,
                        leftError,
                        leftCurrent
                        //floodgate.getCurrent()
                );

                lastError = leftError;
            }
            //floodgate.display(100);
        }
    }

    private void displayLauncherSpeed() {
        speedMsg.setValue("%5.3f", speed);
    }

    private void displayIntakeSpeed() {
        intakeSpeedMsg.setValue("%5.2f", intakeSpeed);
    }

    private void displayTriggerSpeed() {
        triggerSpeedMsg.setValue("%5.2f", triggerSpeed);
    }

    private void setPID( ) {
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfLauncher);
        updateSpeed(launcherSpeed);
    }

    private void runLauncher(boolean run, double speed)  {
        if (run) spinUpStartTime = System.currentTimeMillis();
        updateSpeed(run ? speed : 0);
        Logger.debug("launcher running: %b  speed: %5.0f", run, speed);
    }

    /**
     * Get the velocity of the launcher motors based on the distance to the goal
     *
     * @param distance distance to the goal in inches
     * @return velocity of the launcher motors
     */
    private double getVelocity(double distance) {

        double[] distances  = {     60, 65, 74, 77, 84, 90, 100, 200 };
        double[] velocities = { 25, 26, 27, 28, 29, 30, 31, 38 };

        for (int i = 0; i < distances.length; i++) {
            if (distance < distances[i]) {
                return velocities[i];
            }
        }
        return 0;
    }

    /**
     * Line up with the hive
     * This method is called by another thread. The intent is that this method will be called as long as a button is pressed
     * to keep the robot lined up while shooting.
     */
    private void lineUpWithGoal() {

        Logger.debug("Lining up");

        double distance = 0;

        if (driveControl.isBusy()) return;

        Pose pose = driveControl.getPose();

        // aim for the center of the goal
        double x = 12.6;
        double y = 13;
        if (pose.getY() < 0) {
            y = -y;
        }

        String alliance = Alliance.get();
        if (alliance.equals(Alliance.RED)) {
            x = -x;
        }

        double a = x - pose.getX();
        double b = y - pose.getY();
        double angle = Math.atan2(b, a);
        double rotation = AngleUnit.normalizeRadians(pose.getHeading() - angle);
        double heading =  AngleUnit.normalizeRadians(pose.getHeading() - rotation);
        Pose newPose = new Pose(pose.getX(), pose.getY(), heading);

        if (! customSpeed) {
            distance = Math.abs(Math.hypot(a, b));
            speed = getVelocity(distance);
        }

        Logger.debug("pose: %s   new: %s  x: %5.1f   y: %5.1f  angle: %5.1f  rotation: %5.1f  alliance: %s  distance: %4.1f  speed: %2.0f",
                pose, newPose, x, y, Math.toDegrees(angle), Math.toDegrees(rotation), alliance, distance, speed);

        if (! driveControl.isBusy()) {
            driveControl.moveToPose(newPose, 0.5, 3000);
        }
    }
}
