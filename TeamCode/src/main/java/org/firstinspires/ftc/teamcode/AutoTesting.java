package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Launch;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.nio.charset.StandardCharsets;

@SuppressWarnings("unused") // Discovered by the FTC SDK through @Autonomous.
@Autonomous(name = "AutoTesting", group = "BioBuzz")
public class AutoTesting extends LinearOpMode {
    private static final long TELEMETRY_INTERVAL_NS = 100_000_000L;
    // Team settings. Power is from 0 to 1. Times are in seconds.
    private static final double LAUNCH_SECONDS = 7.0;
    private static final double BACK_HEADING_DEGREES = -15.0;
    private static final double TURN_TIMEOUT_SECONDS = 2.0;
    private static final double BACK_POWER = 0.10;
    private static final double BACK_SECONDS = 1.5;
    private static final double FORWARD_LEFT_POWER = 0.20;
    private static final double FORWARD_LEFT_SECONDS = 1.0;
    private static final double LEFT_POWER = 0.50;
    private static final double LEFT_SECONDS = 2.0;
    private static final double START_HEADING_DEGREES = 0.0;

    private final MecanumDrive drive = new MecanumDrive();
    private final Intake intake = new Intake();
    private final Launch launcher = new Launch();
    private String lastTurnResult = "Waiting for first turn";
    private long lastTelemetryTimeNs;
    private long testStartNs;
    private StringBuilder samples;
    private String currentStep = "Waiting for Start";

    @Override
    public void runOpMode() {
        drive.init(hardwareMap);
        intake.init(hardwareMap);
        launcher.init(hardwareMap);
        intake.intakeOff();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        updateTelemetry();
        waitForStart();
        if (!opModeIsActive()) {
            return;
        }

        drive.resetHeading();
        testStartNs = System.nanoTime();
        samples = new StringBuilder("Elapsed ms,Current step,IMU yaw (deg),Drive yaw command (CW positive),"
                + "Drive front left power,Drive back left power,Drive front right power,Drive back right power,"
                + "Drive front left velocity (ticks/s),Drive back left velocity (ticks/s),"
                + "Drive front right velocity (ticks/s),Drive back right velocity (ticks/s)\n");
        String result = "Test interrupted";
        try {
            result = runRoute() ? "Route complete" : "Route interrupted";
        } finally {
            drive.drive(0, 0, 0);
            intake.intakeOff();
            showStep(isStopRequested() ? "Stopped" : result);
            saveSamples();
        }
    }

    // After Start, yaw resets to 0 degrees before these seven steps run.
    // Field-forward points toward the robot's starting left side.
    private boolean runRoute() {
        // 1. Launch for 7 seconds.
        launchFor(LAUNCH_SECONDS);

        // 2. Turn clockwise to -15 degrees, allowing up to 2 seconds.
        if (!turnToAngle(BACK_HEADING_DEGREES, TURN_TIMEOUT_SECONDS)) {
            return false;
        }

        // 3. Drive field-back at 10% power for 1.5 seconds, holding -15 degrees.
        if (!driveFieldBack(BACK_POWER, BACK_SECONDS, BACK_HEADING_DEGREES)) {
            return false;
        }

        // 4. Turn back to the starting heading, allowing up to 2 seconds.
        if (!turnToAngle(START_HEADING_DEGREES, TURN_TIMEOUT_SECONDS)) {
            return false;
        }

        // 5. Drive field-forward-left at 20% power for 1 second.
        move(Direction.FORWARD_LEFT, FORWARD_LEFT_POWER, FORWARD_LEFT_SECONDS);

        // 6. Drive field-left at 50% power for 2 seconds.
        move(Direction.LEFT, LEFT_POWER, LEFT_SECONDS);

        // 7. Turn back to the starting heading, allowing up to 2 seconds, then stop.
        return turnToAngle(START_HEADING_DEGREES, TURN_TIMEOUT_SECONDS);
    }

    // Turn angles are degrees from the startup yaw reset. Positive turns left.
    // Example: turnToAngle(90, 2.0) gives the turn up to two seconds.
    private boolean turnToAngle(double degrees, double timeoutSeconds) {
        if (!opModeIsActive()) {
            return false;
        }
        showStep(String.format(Locale.ROOT, "Turn to %.0f degrees", degrees));
        boolean reachedTarget = drive.turnToAngle(degrees, milliseconds(timeoutSeconds), this,
                this::updateTelemetryDuringMotion);
        lastTurnResult = String.format(Locale.ROOT, "Target %.1f°, measured %.1f° (%s)",
                degrees, drive.getHeadingDegrees(), reachedTarget ? "reached" : "not reached");
        return reachedTarget;
    }

    private enum Direction {
        FORWARD_LEFT(Math.sqrt(0.5), -Math.sqrt(0.5)), LEFT(0, -1);

        final double forward;
        final double strafe;

        Direction(double forward, double strafe) {
            this.forward = forward;
            this.strafe = strafe;
        }
    }

    private void move(Direction direction, double power, double seconds) {
        if (!opModeIsActive()) {
            return;
        }
        showStep(String.format(Locale.ROOT, "Move %s at %.0f%% for %.1f s",
                direction.name(), power * 100, seconds));
        drive.driveFieldRelativeForMS(direction.forward * power, direction.strafe * power,
                0, milliseconds(seconds), this, this::updateTelemetryDuringMotion);
    }

    private boolean driveFieldBack(double power, double seconds, double headingDegrees) {
        showStep(String.format(Locale.ROOT, "Move field BACK at %.0f%% for %.1f s",
                power * 100, seconds));
        return drive.driveFieldRelativeHoldingHeading(-power, headingDegrees,
                milliseconds(seconds), this, this::updateTelemetryDuringMotion);
    }

    private void launchFor(double seconds) {
        showStep(String.format(Locale.ROOT, "Launch for %.1f s", seconds));
        launcher.launchForMS(milliseconds(seconds), intake, this, this::updateTelemetryDuringMotion);
    }

    private void saveSamples() {
        File directory = new File(AppUtil.FIRST_FOLDER, "matchlogs");
        File file = new File(directory, "AutoTesting-" + System.currentTimeMillis() + ".csv");
        try {
            if (!directory.isDirectory() && !directory.mkdirs()) {
                throw new IOException("Cannot create " + directory);
            }
            try (FileOutputStream output = new FileOutputStream(file)) {
                output.write(samples.toString().getBytes(StandardCharsets.UTF_8));
            }
            telemetry.addData("Saved CSV", file.getName());
        } catch (IOException | SecurityException error) {
            RobotLog.ee("AutoTesting", error, "Unable to save drivetrain CSV");
            telemetry.addData("CSV save failed", error.getMessage());
        }
        telemetry.update();
    }

    private void showStep(String step) {
        currentStep = step;
        updateTelemetry();
    }

    private void updateTelemetryDuringMotion() {
        if (System.nanoTime() - lastTelemetryTimeNs >= TELEMETRY_INTERVAL_NS) {
            updateTelemetry();
        }
    }

    private void updateTelemetry() {
        lastTelemetryTimeNs = System.nanoTime();
        telemetry.addData("Current step", currentStep);
        telemetry.addData("Last turn", lastTurnResult);
        launcher.addTelemetry(telemetry);
        double yaw = drive.getHeadingDegrees();
        telemetry.addData("IMU yaw (deg)", yaw);
        if (samples != null) {
            samples.append((lastTelemetryTimeNs - testStartNs) / 1_000_000L)
                    .append(',').append(currentStep).append(',').append(yaw);
        }
        drive.addCommandTelemetry(telemetry, samples);
        if (samples != null) {
            samples.append('\n');
        }
        telemetry.update();
    }
    private long milliseconds(double seconds) {
        return Math.max(0, Math.round(seconds * 1000));
    }
}
