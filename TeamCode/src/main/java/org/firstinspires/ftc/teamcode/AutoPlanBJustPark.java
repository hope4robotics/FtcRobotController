package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@SuppressWarnings("unused") // Discovered by the FTC SDK through @Autonomous.
@Autonomous(name = "AutoPlanBLaunchandPark", preselectTeleOp = "BioBuzzFieldOriented", group = "BioBuzz")
public class AutoPlanBJustPark extends AutoParkRoute {
    // Team settings. Power is from 0 to 1. Times are in seconds.
    private static final double RIGHT_POWER = 0.25;
    private static final double RIGHT_SECONDS = 0.5;
    private static final double BACK_POWER = 0.25;
    private static final double BACK_SECONDS = 0.25;

    public AutoPlanBJustPark() {
        super(true, false);
    }

    @Override
    protected void runRoute() {


        // 1. sleep for 15 seconds.
        sleep(15000);

       // 2.launch for 7 seconds.
        launchFor(7.0);

        // 3. Drive field-left at 50% power for 1 second.
        move(Direction.LEFT, 0.5, 1);

        // 4. Drive field-back at 50% power for 0.5 seconds, then stop.
        move(Direction.FORWARD, BACK_POWER, BACK_SECONDS);
    }
}
