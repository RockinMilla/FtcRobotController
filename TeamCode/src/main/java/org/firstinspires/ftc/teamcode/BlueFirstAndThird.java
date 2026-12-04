package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name="Blue third", group="Robot")
public class BlueFirstAndThird extends LinearOpMode {

    @Override
    public void runOpMode() {
        RockinBot r = new RockinBot(this);

        r.initializeLimelight();
        telemetry.addData("Autonomous Ready", "Shoot, then park");
        telemetry.addData("Version", "v20261204-07");
        telemetry.update();
        waitForStart();

        // Start motors
        r.shooterVelocity(r.LEFT_SHOOTER_VELOCITY+20, r.RIGHT_SHOOTER_VELOCITY+20);
        r.setPValues(r.LEFT_PVALUE, r.RIGHT_PVALUE);
        sleep(2000); // let shooters get up to speed

        // Shoot 1st round: balls 1, 2, 3, & 4
        r.triggerPower(r.TRIGGER_POWER);
        sleep(500);
        r.intakePower(r.INTAKE_POWER);
        sleep(1000);
        r.triggerPower(0);

        // Collect balls from corner
        r.driveToPos(0, -150, 0, 25, 5, 1); // Waypoint to get off the wall
        r.driveToPos(400, -20, -85, 200,5, 2); // Move to collect balls
        r.driveToPos(1000, 0, -85, 50, 2, 2, 0.2); // Collect them
        sleep(700);

        // Shoot corner balls
        r.driveToPos(800, -50, 0, 50, 3,2);
        r.driveToPos(0, 0, 0, 20, 1, 3, 0.5);
        boolean hiveTipped = r.waitForBlueAprilTag(7); // wait for other team to tip the hive
        r.shootSequence();

        // Collect balls from flower
        r.setLumberjackDown();
        r.driveToPos(400, -1000, -90, 100, 5, 4); // get close
        r.driveToPos(770, -1000, -90, 20, 1, 1.5, 0.3); // collect balls
        sleep(1300);
        r.driveToPos(400, -1000, -90, 50, 5 , 1, 0.7); // move back
        sleep(400);
        r.setLumberjackUp();

        // Shoot flower balls
        r.driveToPos(0, 0, 0, 20, 1, 3, 0.7); // Go to shooting position
        r.driveToPos(300, -100, 0, 50, 3,2);
        r.shootSequence();

        // Park
        r.driveToPos(400, -500, 180, 200, 5, 4);
        r.driveToPos(800, -1900, 180, 20, 2, 4, 0.7);
        r.intakePower(0);
    }
}