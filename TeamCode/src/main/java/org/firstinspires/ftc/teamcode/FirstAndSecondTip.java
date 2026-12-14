package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name="2 Two tips", group="Robot")
public class FirstAndSecondTip extends LinearOpMode {

    @Override
    public void runOpMode() {
        RockinBot r = new RockinBot(this);
        r.setPIDFValues(8, 8, 11.7, 11.9);

        telemetry.addData("Autonomous Ready", "Shoot, then park");
        telemetry.addData("Version", "v20261212-03");
        telemetry.update();
        waitForStart();

        // Start motors
        r.shooterVelocity(r.LEFT_SHOOTER_VELOCITY+20, r.RIGHT_SHOOTER_VELOCITY+20);
        sleep(3000); // let shooters get up to speed

        // Shoot 1st round: balls 1, 2, 3, & 4
        r.triggerPower(r.TRIGGER_POWER);
        sleep(1000);
        r.intakePower(r.INTAKE_POWER);
        sleep(1000);
        r.triggerPower(0);

        // Collect balls from corner
        r.driveToPos(1220, -300, 0, 50, 5, 2, 0.8); // Waypoint to get off the wall
        r.driveToPos(1260, -300, 0, 10, 2, 1, 0.7); // Collect the corner pollen
        r.driveToPos(1260, 0, -5, 10, 2, 1, 0.7); // Collect the corner pollen
        r.driveToPos(1260, 0, 5, 10, 2, 1, 0.7); // Collect the corner pollen

        r.shooterVelocity(r.LEFT_SHOOTER_VELOCITY-30, r.RIGHT_SHOOTER_VELOCITY-30);
        sleep(700);

        // Get the second tip
        r.driveToPos(200, -2100, 180, 50, 5, 4, 0.7); // Waypoint to avoid the hive
        r.setLumberjackDown();
        r.driveToPos(-200, -2520, -174, 20, 1, 3, 0.5); // in front of flower
        sleep(200);
        r.driveToPos(-200, -2580, -174, 10, 1, 1, 0.5); // shooting position
        r.triggerPower(r.TRIGGER_POWER); // shoot the corner pollen
        sleep(1000);
        r.driveToPos(-200, -2760, -174, 20, 1, 2); // pick up the flower pollen
        sleep(1000);
        r.triggerPower(0);
        r.driveToPos(-200, -2550, -174, 20, 1, 1); // pull pollen out of the flower
        r.driveToPos(-200, -2760, -174, 20, 1, 1); // go forward to get the pollen
        r.triggerPower(r.TRIGGER_POWER);
        sleep(2000);

        // Park
        r.driveToPos(-200, -2600, -175, 50, 3, 2, 0.5);
        r.setLumberjackUp();
        r.triggerPower(0);
        r.intakePower(0);
        r.driveToPos(200, -2200, 180, 100, 5, 2);
        r.driveToPos(800, -1900, 180, 20, 2, 4, 0.5);
    }
}