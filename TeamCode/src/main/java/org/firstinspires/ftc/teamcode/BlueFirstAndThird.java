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
        telemetry.addData("Version", "v20261204-03");
        telemetry.update();
        waitForStart();

        // Start motors
        r.shooterVelocity(r.LEFT_SHOOTER_VELOCITY, r.RIGHT_SHOOTER_VELOCITY);
        r.setPValues(r.LEFT_PVALUE, r.RIGHT_PVALUE);
        sleep(3000); // let shooters get up to speed

        // Shoot 1st round: balls 1, 2, 3, & 4
        r.triggerPower(r.TRIGGER_POWER);
        sleep(1000);
        r.intakePower(r.INTAKE_POWER);
        sleep(1000);
        r.triggerPower(0);

        // Collect balls from flower
        r.setLumberjackDown();
        r.driveToPos(400, -1000, -90, 20, 1, 4, 0.5); // get close
        r.driveToPos(750, -1000, -90, 20, 1, 1.5, 0.3); // collect balls
        sleep(1300);
        r.driveToPos(400, -1000, -90, 20, 1, 1, 0.5); // move back
        sleep(400);
        r.setLumberjackUp();

        // Shoot flower balls
        r.driveToPos(0, 0, 0, 20, 1, 3, 0.5);
        boolean hiveTipped = r.waitForBlueAprilTag(7); // wait for other team to tip the hive
        r.shootSequence();

        // Collect balls from corner
        r.driveToPos(0, -150, 0, 25, 5, 1, 0.5); // Waypoint to get off the wall
        r.driveToPos(400, -20, -85, 50,2, 3, 0.7); // Move to collect balls
        r.driveToPos(1100, 0, -85, 50, 2, 2, 0.5); // Collect them
        sleep(500);

        // Shoot 4th round: balls 9, 10, 11, & 12
        r.driveToPos(0, 0, 0, 20, 1, 3, 0.7); // Go to shooting position
        r.shootSequence();

        // Park
        r.driveToPos(400, -500, 180, 200, 5, 4, 0.5);
        r.driveToPos(800, -1900, 180, 20, 2, 4, 0.5);
        r.intakePower(0);
    }
}