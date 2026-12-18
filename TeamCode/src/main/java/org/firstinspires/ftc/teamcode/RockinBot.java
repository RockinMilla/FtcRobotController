package org.firstinspires.ftc.teamcode;
import java.util.function.IntPredicate;

// All the things that we use and borrow
import static android.os.SystemClock.sleep;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.MotorControlAlgorithm;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

public class RockinBot {
    // Motors and sensors
    private LinearOpMode o;
    private DcMotorEx intake = null;
    private NormalizedColorSensor color1;
    private NormalizedColorSensor color2;
    private NormalizedColorSensor color3;
    private NormalizedColorSensor color4;
    private NormalizedRGBA color1Reading;
    private NormalizedRGBA color2Reading;
    private NormalizedRGBA color3Reading;
    private NormalizedRGBA color4Reading;
    private String color1Detected = "NONE";
    private String color2Detected = "NONE";
    private String color3Detected = "NONE";
    private String color4Detected = "NONE";
    private static final float BALL_COLOR_GAIN = 4.0f;
    private static final float BALL_COLOR_MIN_INTENSITY = 0.0011f;
    private static final float BALL_COLOR_DOMINANCE = 1.5f;
    private final ElapsedTime ballEjectTimer = new ElapsedTime();
    private boolean ballEjecting;
    private boolean ballEjectArmed = true;
    private final ElapsedTime yellowTimer = new ElapsedTime();
    private boolean yellowTiming;
    private Pose2D pos;
    private double xLoc = 0;
    private double yLoc = 0;
    private double hLoc = 0;
    private DcMotorEx leftShooter = null;
    private DcMotorEx rightShooter = null;
    private PIDFCoefficients leftPidf = null;
    private PIDFCoefficients rightPidf = null;
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotor trigger = null;
    private Servo lumberjackLeft = null;
    private Servo lumberjackRight = null;
    private Limelight3A limelight;
    private static final int APRILTAG_PIPELINE = 0;
    private static final long LIMELIGHT_MAX_STALENESS_MS = 250;
    public GoBildaPinpointDriver odo = null;
    private double leftFrontPower = 0;
    private double rightFrontPower = 0;
    private double leftBackPower = 0;
    private double rightBackPower = 0;
    private double intakeCurrent = 0;
    private double leftShooterPower = 0;
    private double rightShooterPower = 0;
    private double max = 0;
    private double triggerPower = 0;
    double leftShooterSpeed = 1.0;
    double rightShooterSpeed = 1.0;
    double intakePower = 1.0;
    final ElapsedTime runtime = new ElapsedTime();
    final ElapsedTime pinpointTime = new ElapsedTime();

    public final double LEFT_SHOOTER_VELOCITY = 1765;
    public final double RIGHT_SHOOTER_VELOCITY = 1765;
    public final double LEFT_PVALUE = 60;
    public final double RIGHT_PVALUE = 80;
    public final double TRIGGER_POWER = 1;
    public final double INTAKE_POWER = 0.8;

    public RockinBot(LinearOpMode opMode) {
        o = opMode;
        o.telemetry.addData("Version", "v20261013-03");
        o.telemetry.update();
        initializeVars();
    }

    // Allow driving and braking
    public void initializeVars() {
        // Wheel variables
        leftFrontDrive = o.hardwareMap.get(DcMotor.class, "left_front_drive");
        leftBackDrive = o.hardwareMap.get(DcMotor.class, "left_back_drive");
        rightFrontDrive = o.hardwareMap.get(DcMotor.class, "right_front_drive");
        rightBackDrive = o.hardwareMap.get(DcMotor.class, "right_back_drive");

        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        // Initializes the pinpoint
        odo = o.hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        final double X_POD_OFFSET_MM = 114.3;
        final double Y_POD_OFFSET_MM = -165.1;
        odo.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM);
        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.resetPosAndIMU();
        odo.update();

        intake = o.hardwareMap.get(DcMotorEx.class, "intake");
        intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        intake.setDirection(DcMotor.Direction.REVERSE);

        leftShooter = o.hardwareMap.get(DcMotorEx.class, "leftShooter");
        leftShooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftShooter.setDirection(DcMotor.Direction.REVERSE);

        rightShooter = o.hardwareMap.get(DcMotorEx.class, "rightShooter"); // todo: this needs to be "rightshooter" then add the hardware stuff for the left shooter
        rightShooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        //rightShooter.setDirection(DcMotor.Direction.REVERSE);

        leftPidf = leftShooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        rightPidf = rightShooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        setPValues(LEFT_PVALUE, RIGHT_PVALUE);

        trigger = o.hardwareMap.get(DcMotorEx.class, "trigger");
        trigger.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        trigger.setDirection(DcMotor.Direction.REVERSE);

        lumberjackLeft = o.hardwareMap.get(Servo.class, "lumberjackLeft");
        lumberjackRight = o.hardwareMap.get(Servo.class, "lumberjackRight");

        initializeColorSensors();
        initializeLimelight();

        RobotLog.vv("Rockin' Robots", "Hardware Initialized");
    }

    public void initializeLimelight() {
        limelight = o.hardwareMap.get(Limelight3A.class, "limelight");
        if (!limelight.pipelineSwitch(APRILTAG_PIPELINE)) {
            throw new IllegalStateException("Limelight could not select AprilTag pipeline 0");
        }
        limelight.start();
        RobotLog.vv("Rockin' Robots", "Limelight initialized on AprilTag pipeline 0");
    }

    public void initializeColorSensors() {
        color1 = o.hardwareMap.get(NormalizedColorSensor.class, "color1");
        color2 = o.hardwareMap.get(NormalizedColorSensor.class, "color2");
        color3 = o.hardwareMap.get(NormalizedColorSensor.class, "color3");
        color4 = o.hardwareMap.get(NormalizedColorSensor.class, "color4");
        color1.setGain(BALL_COLOR_GAIN);
        color2.setGain(BALL_COLOR_GAIN);
        color3.setGain(BALL_COLOR_GAIN);
        color4.setGain(BALL_COLOR_GAIN);
        color1Reading = color1.getNormalizedColors();
        color2Reading = color2.getNormalizedColors();
        color3Reading = color3.getNormalizedColors();
        color4Reading = color4.getNormalizedColors();
        RobotLog.vv("Rockin' Robots", "Intake color sensors initialized");
    }

    private String detectBallColor(NormalizedRGBA color) {
        if (color.red >= BALL_COLOR_MIN_INTENSITY
                && color.red > color.green * BALL_COLOR_DOMINANCE
                && color.red > color.blue * BALL_COLOR_DOMINANCE) {
            return "RED";
        }
        if (color.blue >= BALL_COLOR_MIN_INTENSITY
                && color.blue > color.green * BALL_COLOR_DOMINANCE
                && color.blue > color.red * BALL_COLOR_DOMINANCE) {
            return "BLUE";
        }
        return "NONE";
    }

    private String detectYellowColor(NormalizedRGBA color) {
        // The measured yellow sample has green stronger than both red and blue.
        if (color.green >= BALL_COLOR_MIN_INTENSITY
                && color.green > color.red * BALL_COLOR_DOMINANCE
                && color.green > color.blue * BALL_COLOR_DOMINANCE) {
            return "YELLOW";
        }
        return "NONE";
    }

    public boolean hasBallDetected() {
        if (color1 == null || color2 == null) {
            throw new IllegalStateException("Call initializeColorSensors() before hasBallDetected()");
        }
        color1Reading = color1.getNormalizedColors();
        color2Reading = color2.getNormalizedColors();
        color1Detected = detectBallColor(color1Reading);
        color2Detected = detectBallColor(color2Reading);
        return color1Detected.equals("RED") || color1Detected.equals("BLUE")
                || color2Detected.equals("RED") || color2Detected.equals("BLUE");
    }

    public boolean yellowDetected() {
        if (!hasYellowDetected()) {
            yellowTiming = false;
            return false;
        }
        if (!yellowTiming) {
            yellowTimer.reset();
            yellowTiming = true;
        }
        return yellowTimer.seconds() > 1.5;
    }

    public boolean hasYellowDetected() {
        if (color3 == null || color4 == null) {
            throw new IllegalStateException("Call initializeColorSensors() before hasYellowDetected()");
        }
        color3Reading = color3.getNormalizedColors();
        color4Reading = color4.getNormalizedColors();
        color3Detected = detectYellowColor(color3Reading);
        color4Detected = detectYellowColor(color4Reading);
        return color3Detected.equals("YELLOW") && color4Detected.equals("YELLOW");
    }

    public void printColorSensorDataOnScreen() {
        o.telemetry.addData("color1", "%s R:%.4f G:%.4f B:%.4f",
                color1Detected, color1Reading.red, color1Reading.green, color1Reading.blue);
        o.telemetry.addData("color2", "%s R:%.4f G:%.4f B:%.4f",
                color2Detected, color2Reading.red, color2Reading.green, color2Reading.blue);
        o.telemetry.addData("color3", "%s R:%.4f G:%.4f B:%.4f",
                color3Detected, color3Reading.red, color3Reading.green, color3Reading.blue);
        o.telemetry.addData("color4", "%s R:%.4f G:%.4f B:%.4f",
                color4Detected, color4Reading.red, color4Reading.green, color4Reading.blue);
        o.telemetry.addData("Intake auto eject", ballEjecting);
    }

    // Keep the detection active for the ejection window without blocking driving.
    public boolean redBlueDetected(boolean intakeEnabled) {
        boolean ballDetected = hasBallDetected();
        if (!intakeEnabled) {
            ballEjecting = false;
        }
        if (ballEjecting) {
            if (ballEjectTimer.seconds() >= 0.7) {
                ballEjecting = false;
            }
        } else if (!ballDetected) {
            ballEjectArmed = true;
        } else if (ballEjectArmed && intakeEnabled) {
            ballEjectTimer.reset();
            ballEjecting = true;
            ballEjectArmed = false;
        }
        return ballEjecting;
    }

    public boolean hasAprilTag() {
        return hasAprilTag(Integer.MIN_VALUE, Integer.MAX_VALUE);
    }

    public boolean hasRedAprilTag() {
        return hasAprilTag(30, 37);
    }

    public boolean hasBlueAprilTag() {
        return hasAprilTag(38, 45);
    }

    private boolean hasAprilTag(int minId, int maxId) {
        return hasAprilTag(id -> id >= minId && id <= maxId);
    }

    private boolean hasAprilTag(IntPredicate matchesId) {
        LLResult result = getAprilTagResult();
        if (result == null) {
            return false;
        }
        for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
            int id = fiducial.getFiducialId();
            if (matchesId.test(id)) {
                return true;
            }
        }
        return false;
    }

    private LLResult getAprilTagResult() {
        if (limelight == null) {
            throw new IllegalStateException("Call initializeLimelight() before reading AprilTags");
        }
        LLResult result = limelight.getLatestResult();
        if (!limelight.isRunning()
                || result == null
                || !result.isValid()
                || result.getPipelineIndex() != APRILTAG_PIPELINE
                || !(result.getStaleness() <= LIMELIGHT_MAX_STALENESS_MS)) {
            return null;
        }
        return result;
    }

    public void printAprilTagDataOnScreen() {
        LLResult result = getAprilTagResult();
        boolean visible = result != null && !result.getFiducialResults().isEmpty();
        o.telemetry.addData("AprilTag visible", visible);
        if (!visible) {
            o.telemetry.addData("AprilTag distance", "N/A - no fresh tag detected");
            return;
        }
        for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
            String caption = "AprilTag " + fiducial.getFiducialId() + " distance";
            Pose3D pose = fiducial.getTargetPoseCameraSpace();
            if (pose == null) {
                o.telemetry.addData(caption, "N/A - enable Full 3D in pipeline 0");
                continue;
            }
            Position position = pose.getPosition().toUnit(DistanceUnit.METER);
            double distance = Math.hypot(Math.hypot(position.x, position.y), position.z);
            if (!Double.isFinite(distance) || distance <= 0) {
                o.telemetry.addData(caption, "N/A - invalid 3D pose; check pipeline 0");
                continue;
            }
            o.telemetry.addData(caption, "%.2f m (%.1f in)", distance,
                    DistanceUnit.INCH.fromMeters(distance));
        }
    }

    public void waitForAprilTag() {
        waitForAprilTag(Integer.MIN_VALUE, Integer.MAX_VALUE, 30);
    }

    public boolean waitForRedAprilTag() {
        return waitForRedAprilTag(30);
    }

    public boolean waitForRedAprilTag(double maxTimeoutSeconds) {
        return waitForAprilTag(30, 37, maxTimeoutSeconds);
    }

    public boolean waitForBlueAprilTag() {
        return waitForBlueAprilTag(30);
    }

    public boolean waitForBlueAprilTag(double maxTimeoutSeconds) {
        return waitForAprilTag(38, 45, maxTimeoutSeconds);
    }

    public boolean waitForSecondAprilTag() {
        return waitForSecondAprilTag(30);
    }

    public boolean waitForSecondAprilTag(double maxTimeoutSeconds) {
        return waitForAprilTag(id -> (id >= 30 && id <= 33) || (id >= 38 && id <= 41), maxTimeoutSeconds);
    }

    private boolean waitForAprilTag(int minId, int maxId, double maxTimeoutSeconds) {
        return waitForAprilTag(id -> id >= minId && id <= maxId, maxTimeoutSeconds);
    }

    private boolean waitForAprilTag(IntPredicate matchesId, double maxTimeoutSeconds) {
        if (Double.isNaN(maxTimeoutSeconds) || maxTimeoutSeconds < 0) {
            throw new IllegalArgumentException("AprilTag timeout must be non-negative");
        }
        runtime.reset();
        while (!o.isStopRequested()
                && runtime.seconds() < maxTimeoutSeconds) {
            if (hasAprilTag(matchesId)) {
                return true;
            }
            o.idle();
        }
        return false;
    }

    public void stopLimelight() {
        if (limelight != null) {
            limelight.stop();
        }
    }

    // Remote control driving functions
    public void setWheelPower(double leftStickY, double leftStickX, double rightStickX) {
        double wheelMultiplier = 0.85;
        double forward = leftStickY;
        double strafe = -leftStickX;

        leftFrontPower = (forward + strafe + rightStickX) * wheelMultiplier;
        rightFrontPower = (forward - strafe - rightStickX) * wheelMultiplier;
        leftBackPower = (forward - strafe + rightStickX) * wheelMultiplier;
        rightBackPower = (forward + strafe - rightStickX) * wheelMultiplier;

        max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));
        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        } else if (max <= 0.05) {
            leftFrontPower = 0;
            rightFrontPower = 0;
            leftBackPower = 0;
            rightBackPower = 0;
        }

        // Send calculated power to wheels
        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);

        RobotLog.vv("Rockin' Robots", "Wheel power: %.2f, %.2f, %.2f, %.2f",
                leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
    }

    public void adjustLeftPValue(double delta) {
        leftPidf.p = Math.max(0.0, leftPidf.p + delta);
        leftShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, leftPidf);
        RobotLog.vv("Rockin' Robots", "PIDF changed. New p value: " + leftPidf.p);
    }
    public void adjustRightPValue(double delta) {
        rightPidf.p = Math.max(0.0, rightPidf.p + delta);
        rightShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, rightPidf);
        RobotLog.vv("Rockin' Robots", "PIDF changed. New p value: " + rightPidf.p);
    }

    public void setLeftPValue(double pValue) {
        leftPidf.p = Math.max(0.0, pValue);
        leftShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, leftPidf);
        RobotLog.vv("Rockin' Robots", "Left PIDF changed. New p value: " + leftPidf.p);
    }
    public void setRightPValue(double pValue) {
        rightPidf.p = Math.max(0.0, pValue);
        rightShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, rightPidf);
        RobotLog.vv("Rockin' Robots", "Right PIDF changed. New p value: " + rightPidf.p);
    }

    public void setPValues(double leftPValue, double rightPValue){
        setLeftPValue(leftPValue);
        setRightPValue(rightPValue);
    }

    public void setPIDFValues(double leftPValue, double rightPValue, double leftFValue, double rightFValue) {
        leftPidf = new PIDFCoefficients(leftPValue, 0, 0, leftFValue, MotorControlAlgorithm.PIDF);
        rightPidf = new PIDFCoefficients(rightPValue, 0, 0, rightFValue, MotorControlAlgorithm.PIDF);
        setPValues(leftPValue, rightPValue);
    }

    public void setLumberjackPositions(double leftPosition, double rightPosition) {
        lumberjackLeft.setPosition(leftPosition);
        lumberjackRight.setPosition(rightPosition);

        RobotLog.vv("Rockin' Robots", "Lumberjack positions: left %.2f, right %.2f", leftPosition, rightPosition);
    }

    public void setLumberjackDown(){
        setLumberjackPositions(0.1, 0.64);
    } // was .655

    public void setLumberjackUp(){
        setLumberjackPositions(0.73, 0.015);
    }

    /*
    public void releaseLumberjacks() {
        ServoController rightcontroller = lumberjackRight.getController();
        ServoController leftcontroller = lumberjackLeft.getController();
        if (!(rightcontroller instanceof ServoControllerEx)) { // todo: you don't need this AI-slop
            RobotLog.ee("Rockin' Robots", "Cannot release only the lumberjack: servo controller does not support per-port PWM");
            return;
        }
        if(!(leftcontroller instanceof ServoControllerEx)){
            RobotLog.ee("Rockin' Robots", "Cannot release only the lumberjack: servo controller does not support per-port PWM");
            return;
        }

        ((ServoControllerEx) rightcontroller).setServoPwmDisable(lumberjackRight.getPortNumber());
        ((ServoControllerEx) leftcontroller).setServoPwmDisable(lumberjackLeft.getPortNumber());
        RobotLog.vv("Rockin' Robots", "Lumberjack PWM disabled");
    }
    */

    public void shooterVelocity(double lVel, double rVel) {
        RobotLog.vv("Rockin' Robots", "shooterPower(%.2f, %.2f)", lVel, rVel);

        leftShooterSpeed = lVel;
        rightShooterSpeed = rVel;

        leftShooter.setVelocity(lVel);
        rightShooter.setVelocity(rVel);
    }

    public double getLeftShooterVelocity() {
        return leftShooter.getVelocity();
    }
    public double getRightShooterVelocity() {
        return rightShooter.getVelocity();
    }

    public boolean getPinpointPosition() {     // Finds robot position
        pinpointTime.reset();

        // Wait until Pinpoint is ready (up to 1s total).
        while (odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.NOT_READY
                && pinpointTime.seconds() < 1) {
            RobotLog.vv("Rockin' Robots", "Pinpoint NOT_READY, status=" + odo.getDeviceStatus());
            stopMoving();
            sleep(10);
        }
        if (odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.NOT_READY) {
            RobotLog.vv("Rockin' Robots", "getPinpointPosition: timed out waiting for READY");
            return false;
        }

        // Read until we get non-NaN values, sharing the same 1s budget.
        do {
            odo.update();
            pos = odo.getPosition();
            xLoc = pos.getX(DistanceUnit.MM);
            yLoc = pos.getY(DistanceUnit.MM);
            hLoc = pos.getHeading(AngleUnit.DEGREES);
            if (!Double.isNaN(xLoc) && !Double.isNaN(yLoc) && !Double.isNaN(hLoc)) {
                //RobotLog.vv("Rockin' Position",
                //        "New Position: {X: %.1f, Y: %.1f, H: %.1f}", xLoc, yLoc, hLoc);
                return true;
            }
            RobotLog.vv("Rockin' Robots", "Pinpoint returned NaN, status=" + odo.getDeviceStatus());
            stopMoving();
            sleep(10);
        } while (pinpointTime.seconds() < 1);

        RobotLog.vv("Rockin' Robots", "getPinpointPosition: timed out with NaN values");
        return false;
    }

    public void stopMoving() {
        RobotLog.vv("Rockin' Robots", "stopMoving() position: {X: %.1f, Y: %.1f, H: %.1f}", xLoc, yLoc, hLoc);
        leftFrontDrive.setPower(0);
        rightFrontDrive.setPower(0);
        leftBackDrive.setPower(0);
        rightBackDrive.setPower(0);
    }

    public void driveForward(int ms) {
        leftFrontDrive.setPower(-0.5); // clock
        rightFrontDrive.setPower(-0.5); // counter
        leftBackDrive.setPower(-0.5); // counter
        rightBackDrive.setPower(-0.5); // clock
        sleep(ms);
        stopMoving();
    }

    public void driveBack(int ms) {
        leftFrontDrive.setPower(0.5); // counter
        rightFrontDrive.setPower(0.5); // clock
        leftBackDrive.setPower(0.5); // clock
        rightBackDrive.setPower(0.5); // counter
        sleep(ms);
        stopMoving();
    }

    public void driveRight(int ms) {
        leftFrontDrive.setPower(0.5); // clock
        rightFrontDrive.setPower(0.5); // clock
        leftBackDrive.setPower(-0.5); // clock
        rightBackDrive.setPower(-0.5); // clock
        sleep(ms);
        stopMoving();
    }

    public void driveToPos(double xTarget, double yTarget, double hTarget,
                           double xyAccuracy, double hAccuracy, double maxDuration) {
        driveToPos(xTarget, yTarget, hTarget, xyAccuracy, hAccuracy, maxDuration, 1.0);
    }

    public void driveToPos(double xTarget, double yTarget, double hTarget,
                           double xyAccuracy, double hAccuracy, double maxDuration,
                           double maxDriveSpeed) {
        RobotLog.vv("Rockin' Robots", "driveToPos() target: {X: %.1f, Y: %.1f, H: %.1f}, xyAccuracy: %.1f, hAccuracy: %.1f, maxDuration: %.1f, maxDriveSpeed: %.2f",
                xTarget, yTarget, hTarget, xyAccuracy, hAccuracy, maxDuration, maxDriveSpeed);
        if (!getPinpointPosition()) {
            RobotLog.vv("Rockin' Robots", "driveToPos ABORT: initial Pinpoint read failed");
            return;
        }

        double xDistance = xTarget - xLoc;
        double yDistance = yTarget - yLoc;
        double hDistance = hTarget - hLoc;
        if (hDistance > 180) hDistance -= 360;
        if (hDistance < -180) hDistance += 360;

        runtime.reset();
        while (o.opModeIsActive()
                && runtime.seconds() < maxDuration
                && (Math.abs(xDistance) > xyAccuracy
                || Math.abs(yDistance) > xyAccuracy
                || Math.abs(hDistance) > hAccuracy)) {
            double angleRadians = Math.toRadians(hLoc);
            double xRotatedDistance = xDistance * Math.cos(angleRadians)
                    + yDistance * Math.sin(angleRadians);
            double yRotatedDistance = -xDistance * Math.sin(angleRadians)
                    + yDistance * Math.cos(angleRadians);

            double xCmd = xRotatedDistance * 0.003;
            double yCmd = yRotatedDistance * 0.003;
            double hCmd = hDistance * 0.03;

            leftFrontPower = yCmd + xCmd - hCmd;
            rightFrontPower = yCmd - xCmd + hCmd;
            leftBackPower = yCmd - xCmd - hCmd;
            rightBackPower = yCmd + xCmd + hCmd;

            max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
            max = Math.max(max, Math.abs(leftBackPower));
            max = Math.max(max, Math.abs(rightBackPower));
            if (max > maxDriveSpeed) {
                double scale = maxDriveSpeed / max;
                leftFrontPower *= scale;
                rightFrontPower *= scale;
                leftBackPower *= scale;
                rightBackPower *= scale;
            } else if (max > 0.001 && max < 0.15) {
                double boost = 0.15 / max;
                leftFrontPower *= boost;
                rightFrontPower *= boost;
                leftBackPower *= boost;
                rightBackPower *= boost;
            }

            leftFrontDrive.setPower(leftFrontPower);
            rightFrontDrive.setPower(rightFrontPower);
            leftBackDrive.setPower(leftBackPower);
            rightBackDrive.setPower(rightBackPower);

            if (!getPinpointPosition()) {
                RobotLog.vv("Rockin' Robots", "driveToPos ABORT: Pinpoint read failed mid-move");
                stopMoving();
                return;
            }

            xDistance = xTarget - xLoc;
            yDistance = yTarget - yLoc;
            hDistance = hTarget - hLoc;
            if (hDistance > 180) hDistance -= 360;
            if (hDistance < -180) hDistance += 360;
            o.idle();
        }
        stopMoving();
    }

    public void intakePower(double power) {
        RobotLog.vv("Rockin' Robots", "intakePower(%.2f)", power);
        intakePower = power;
        intake.setPower(power);
    }

    public void triggerPower(double power) {
        triggerPower = power;
        trigger.setPower(power);
    }

    public void shootSequence(){
        sleep(100);
        triggerPower(1);
        sleep(1500);
        triggerPower(0);
        sleep(200);
    }

    public void printDataOnScreen() {
        intakeCurrent = intake.getCurrent(CurrentUnit.MILLIAMPS);
        rightShooterPower = rightShooter.getCurrent(CurrentUnit.MILLIAMPS);
        leftShooterPower = leftShooter.getCurrent(CurrentUnit.MILLIAMPS);

        o.telemetry.addData("Left shooter speed and Power", "%.2f, %.0f mA", leftShooterSpeed, leftShooterPower);
        o.telemetry.addData("Right shooter speed and Power", "%.2f, %.0f mA", rightShooterSpeed, rightShooterPower);
        o.telemetry.addData("Intake power and current", "%.2f, %.0f mA", intakePower, intakeCurrent);
        o.telemetry.addData("Trigger Power", "%.2f", triggerPower);
        o.telemetry.addData("Front left/Right", "%4.2f, %4.2f", leftFrontPower, rightFrontPower);
        o.telemetry.addData("Back left/Right", "%4.2f, %4.2f", leftBackPower, rightBackPower);
        o.telemetry.addData("Left P value", "%.2f", leftShooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER).p);
        o.telemetry.addData("Right P value", "%.2f", rightShooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER).p);
        o.telemetry.addData("Lumberjack Left position", "%.2f", lumberjackLeft.getPosition());
        o.telemetry.addData("Lumberjack Right position", "%.2f", lumberjackRight.getPosition());

        o.telemetry.update();
    }
}
