package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@SuppressWarnings("unused") // Discovered by the FTC SDK through @Autonomous.
@Autonomous(name = "AutoPlanCLaunchandPark", group = "BioBuzz")
public class AutoPlanCLaunchandPark extends AutoParkRoute {
    // Team settings. Power is from 0 to 1. Times are in seconds.
    private static final double RIGHT_POWER = 0.50;
    private static final double RIGHT_SECONDS = 1.0;
    private static final double BACK_POWER = 0.50;
    private static final double BACK_SECONDS = 0.5;
    private static final double LAUNCH_SECONDS = 7.0;

    public AutoPlanCLaunchandPark() {
        super(false, true);
    }

    @Override
    protected void runRoute() {
        // 1. Launch for 7 seconds.
        launchFor(LAUNCH_SECONDS);

        // 2. Drive field-right at 50% power for 1 second.
        move(Direction.RIGHT, RIGHT_POWER, RIGHT_SECONDS);

        // 3. Drive field-back at 50% power for 0.5 seconds, then stop.
        move(Direction.BACK, BACK_POWER, BACK_SECONDS);
    }
}
