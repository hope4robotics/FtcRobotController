package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@SuppressWarnings("unused") // Discovered by the FTC SDK through @Autonomous.
@Autonomous(name = "AutoPlanBLaunchandPark", preselectTeleOp = "BioBuzzFieldOriented", group = "BioBuzz")
public class AutoPlanBLaunchandPark extends AutoParkRoute {
    // Team settings. Power is from 0 to 1. Times are in seconds.
    private static final double RIGHT_POWER = 0.25;
    private static final double RIGHT_SECONDS = 0.5;
    private static final double BACK_POWER = 0.25;
    private static final double BACK_SECONDS = 0.25;

    public AutoPlanBLaunchandPark() {
        super(true, true);
    }

    @Override
    protected void runRoute() {


        // 1. sleep for 15 seconds.
        sleep(15000);

       // 2.launch for 7 seconds.
        launchFor(7.0);

        // 3. Drive field-left at 50% power for 1 second.
        move(Direction.RIGHT, 0.75, 0.3);

        sleep(500);

        turnToAngle(180,2);

        sleep(500);

        // 4. Drive field-back at 50% power for 0.5 seconds, then stop.
        move(Direction.BACK, 0.70, 1);

        sleep(500);

        turnToAngle(180,1);

    }
}
