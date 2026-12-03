package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Launch;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumDrive;

abstract class AutoParkRoute extends LinearOpMode {


    private final MecanumDrive drive = new MecanumDrive();
    private final Intake intake = new Intake();
    private final Launch launcher = new Launch();
    private final boolean launchBeforeParking;
    private final double fieldDirectionSign;

    AutoParkRoute(boolean startsOppositePlanA, boolean launchBeforeParking) {
        // A yaw reset at a 180-degree offset reverses both field axes.
        fieldDirectionSign = startsOppositePlanA ? -1.0 : 1.0;
        this.launchBeforeParking = launchBeforeParking;
    }

    @Override
    public final void runOpMode() {
        drive.init(hardwareMap);
        if (launchBeforeParking) {
            intake.init(hardwareMap);
            launcher.init(hardwareMap);
        }

        showStep("Waiting for Start");
        waitForStart();
        if (!opModeIsActive()) {
            return;
        }
        drive.resetHeading();
        try {
            runRoute();
        } finally {
            drive.drive(0, 0, 0);
            if (launchBeforeParking) {
                launcher.launch(false);
                intake.intakeOff();
            }
        }
        showStep(isStopRequested() ? "Stopped" : "Park route complete");
    }

    protected abstract void runRoute();

    protected enum Direction {
        RIGHT(0, 1), BACK(-1, 0), LEFT(0, -1), FORWARD(1, 0),
        FORWARD_LEFT(Math.sqrt(0.5), -Math.sqrt(0.5)),
        FORWARD_RIGHT(Math.sqrt(0.5), Math.sqrt(0.5)),
        BACK_LEFT(-Math.sqrt(0.5), -Math.sqrt(0.5)),
        BACK_RIGHT(-Math.sqrt(0.5), Math.sqrt(0.5));

        final double forward;
        final double strafe;

        Direction(double forward, double strafe) {
            this.forward = forward;
            this.strafe = strafe;
        }
    }

    // Directions use the common field frame, including Plan B's opposite starting pose.
    protected final void move(Direction direction, double power, double seconds) {
        if (opModeIsActive()) {
            showStep(String.format("Move %s at %.0f%% for %.1f s",
                    direction.name(), power * 100, seconds));
            drive.driveFieldRelativeForMS(fieldDirectionSign * direction.forward * power,
                    fieldDirectionSign * direction.strafe * power, 0,
                    Math.max(0, Math.round(seconds * 1000)), this);
        }
    }

    protected final void launchFor(double seconds) {
        if (opModeIsActive()) {
            showStep(String.format("Launch for %.1f s", seconds));
            launcher.launchForMS(Math.max(0, Math.round(seconds * 1000)), intake, this);
        }
    }

    /** Turns to startup-relative yaw in degrees. Positive turns left. Timeout is in seconds. */
    protected final boolean turnToAngle(double degrees, double timeoutSeconds) {
        if (!opModeIsActive()) {
            return false;
        }
        showStep(String.format("Turn to %.0f degrees", degrees));
        boolean reached = drive.turnToAngle(degrees,
                Math.max(0, Math.round(timeoutSeconds * 1000)), this);
        showStep(String.format("Turn to %.0f degrees: %s", degrees,
                reached ? "reached" : "interrupted or timed out"));
        return reached;
    }

    private void showStep(String step) {
        telemetry.addData("Current step", step);
        telemetry.update();
    }
}
