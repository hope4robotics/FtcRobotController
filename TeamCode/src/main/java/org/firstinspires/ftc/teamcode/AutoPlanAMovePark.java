package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@SuppressWarnings("unused") // Discovered by the FTC SDK through @Autonomous.
@Autonomous(name = "AutoPlanAMovePark", preselectTeleOp = "BioBuzzFieldOriented", group = "BioBuzz")
public class AutoPlanAMovePark extends AutoParkRoute {

    public AutoPlanAMovePark() {
        super(false, true);
    }

    @Override
    protected void runRoute() {

        sleep(500);

        move(Direction.RIGHT, .3, 0.6);

        //3.stop for 0.5 seconds
        sleep(500);

        turnToAngle(0,2);

        // 4. Drive field-back at 50% power for 3.0 seconds, then stop.
//        move(Direction.BACK, BACK_POWER, BACK_SECONDS);
    }
}
