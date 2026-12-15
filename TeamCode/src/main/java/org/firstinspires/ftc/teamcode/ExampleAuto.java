package org.firstinspires.ftc.teamcode;


import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
@Autonomous(name="Linear auto example")
public class ExampleAuto extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        // initialize out auto actions and put them in a var
        AutoActions autoActions = new AutoActions(hardwareMap);
        // waits until the start button gets pressed
        waitForStart();

        // drive over to other side ...
        boolean tipped = autoActions.waitForUpwardAngle(true, -1);
        if (tipped) {
            autoActions.shoot(1000);
        }
        // park ...

    }
}
