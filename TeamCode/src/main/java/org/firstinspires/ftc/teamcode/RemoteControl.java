package org.firstinspires.ftc.teamcode;

// All the things that we use and borrow
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

@TeleOp(name="Remote Control", group="Linear OpMode")
public class RemoteControl extends LinearOpMode {
    private final VelocityGraph velocityGraph = VelocityGraph.getInstance();
    @Override

    //Op mode runs when the robot runs. It runs the whole time.
    public void runOpMode() {
        RockinBot r = new RockinBot(this);

        double leftShooterVelocity = r.LEFT_SHOOTER_VELOCITY;
        double rightShooterVelocity = r.RIGHT_SHOOTER_VELOCITY;
        double leftPValue = r.LEFT_PVALUE;
        double rightPValue = r.RIGHT_PVALUE;
        double intakePower = r.INTAKE_POWER;
        double triggerPower = r.TRIGGER_POWER;

        // Wait for the game to start (driver presses PLAY)
        telemetry.addData("Remote Control Ready", "press PLAY");
        RobotLog.vv("Rockin' Robots", "Remote Control Ready");
        telemetry.addData("This code was last updated", "12/16/2026, 5:42 pm"); // Todo: Update this date when the code is updated
        telemetry.update();

        waitForStart();
        r.intakePower(intakePower);
        r.shooterVelocity(leftShooterVelocity, rightShooterVelocity);
        velocityGraph.start();

        // Run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            r.setWheelPower(-gamepad1.left_stick_y, -gamepad1.left_stick_x, gamepad1.right_stick_x);

            // Control the trigger
            if(gamepad1.right_trigger > 0) {
                r.triggerPower(triggerPower);
            } else if(gamepad1.left_trigger > 0) {
                r.triggerPower(-triggerPower);
            } else {
                r.triggerPower(0);
            }

            // Control the intake
            if(gamepad1.circle) {
                r.intakePower(intakePower);
            } else if(gamepad1.square) {
                r.intakePower(-intakePower);
            } else if(gamepad1.cross) {
                r.intakePower(0);
            } else if (r.redBlueDetected()) {
                r.intakePower(-intakePower);
            } else if (r.redBlueDetected() == false) {
                r.intakePower(intakePower);
            }

            // Control the lumberjack
            if(gamepad1.dpad_left) {
                r.setLumberjackDown();
            } else if(gamepad1.dpad_right) {
                r.setLumberjackUp();
            }

            // Gamepad2 stuff - find good values for trigger, pValue, and intake
            if(gamepad2.dpadLeftWasReleased()) {
                rightPValue = rightPValue - 2;
                r.adjustRightPValue(-2);
            } else if(gamepad2.dpadRightWasReleased()) {
                rightPValue = rightPValue + 2;
                r.adjustRightPValue(2);
            } else if(gamepad2.dpadUpWasReleased()) {
                leftPValue = leftPValue + 2;
                r.adjustLeftPValue(2);
            } else if(gamepad2.dpadDownWasReleased()) {
                leftPValue = leftPValue - 2;
                r.adjustLeftPValue(-2);
            }

            if(gamepad2.circleWasReleased()) {
                rightShooterVelocity = rightShooterVelocity + 5;
                r.shooterVelocity(leftShooterVelocity, rightShooterVelocity);
            } else if(gamepad2.squareWasReleased()) {
                rightShooterVelocity = rightShooterVelocity - 5;
                r.shooterVelocity(leftShooterVelocity, rightShooterVelocity);
            } else if(gamepad2.triangleWasReleased()) {
                leftShooterVelocity = leftShooterVelocity + 5;
                r.shooterVelocity(leftShooterVelocity, rightShooterVelocity);
            } else if(gamepad2.xWasReleased()) {
                leftShooterVelocity = leftShooterVelocity - 5;
                r.shooterVelocity(leftShooterVelocity, rightShooterVelocity);
            }

            if (gamepad2.rightBumperWasReleased()) {
                intakePower = Math.min(1, intakePower + 0.05);
            } else if (gamepad2.leftBumperWasReleased()) {
                intakePower = Math.max(-1, intakePower - 0.05);
            }

            velocityGraph.record(r.getLeftShooterVelocity(), r.getRightShooterVelocity(),
                    leftShooterVelocity, rightShooterVelocity, leftPValue, rightPValue);
            
            r.printDataOnScreen();
            idle();
        }
    }
}