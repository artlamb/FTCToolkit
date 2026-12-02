package competition;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import common.Alliance;
import common.Auto;
import common.Logger;

@Autonomous(name="Audience Shoot Flower", group="Competition")

public class AutoAudienceShootFlower extends LinearOpMode {

    @Override
    public void runOpMode() {

        try {
            Auto.PathState[] order = {
                    Auto.PathState.START_HIVE_DOWN,
                    Auto.PathState.SHOOT_TWO,
                    Auto.PathState.FLOWER_AUDIENCE,
                    Auto.PathState.PARK_AUDIENCE
            };

            Auto auto = new Auto(this, Alliance.Type.BLUE, order,29, 0);

            auto.runAuto();

        } catch (Exception e) {
            Logger.error(e, "Exception");
            throw e;
        }
    }
}
