package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

// so we can update them quickly and easily.
@Autonomous(name="Blue Second", group="Robot")
public class BlueSecondTipOnly extends LinearOpMode {

    @Override
    public void runOpMode() {
        RockinBot r = new RockinBot(this);

        r.initializeLimelight();  
        telemetry.addData("Autonomous Ready", "Shoot twice, then park");
        telemetry.addData("Version", "v20261203-03");
        telemetry.addData("AprilTag visible", r.hasAprilTag());
        telemetry.update();
        waitForStart();

        // Start motors
        r.shooterVelocity(r.LEFT_SHOOTER_VELOCITY, r.RIGHT_SHOOTER_VELOCITY);
        r.setPValues(r.LEFT_PVALUE, r.RIGHT_PVALUE);
        sleep(3000); // let shooters get up to speed

        boolean hiveTipped = r.waitForBlueAprilTag(15); // wait for other team to tip the hive


        if (hiveTipped) {
            // Shoot 1st round: balls 1, 2, 3, & 4
            r.triggerPower(r.TRIGGER_POWER);
            sleep(800);
            r.intakePower(r.INTAKE_POWER);
            sleep(800);
            r.triggerPower(0);

            // Collect balls from flower
            r.intakePower(1);
            r.driveToPos(-400, -500, 0, 25, 5, 1, 0.6); // Waypoint to get off the wall
            r.setLumberjackDown();
            sleep(500);
            r.driveToPos(-400, -200, 0, 10, 2, 2, 0.4); // Collect them
            sleep(1000);
            r.driveToPos(-400, -500, 0, 25, 5, 1, 0.6); // Waypoint to get off the wall
            r.setLumberjackUp(); //up

            // Shoot 2nd round: balls 5, 6, 7, & 8
            r.driveToPos(0, -500, 0, 50, 5, 1);
            r.driveToPos(0, 0, 0, 20, 1, 3, 0.7);
            r.triggerPower(r.TRIGGER_POWER);
            sleep(800);
            r.intakePower(r.INTAKE_POWER);
            sleep(2000);
            r.triggerPower(0);
            r.intakePower(0);
        } else {
            telemetry.addData("Hive timeout", "Skipping to park");
            telemetry.update();
            r.shooterVelocity(0, 0);
        }

        // Park
        r.driveToPos(0, -360, 0, 200, 5, 1);
        r.driveToPos(-1150, -360, 0, 50, 2, 4, 0.7);
        r.stopLimelight();
    }
}