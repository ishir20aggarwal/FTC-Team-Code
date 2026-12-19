
package org.firstinspires.ftc.teamcode.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.follower.Follower;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.teamcode.pedro.Constants;

@TeleOp(name="MainBiobuzz", group="TeleOp")
public class MainBiobuzz extends LinearOpMode {

    private DcMotorEx leftFront, rightFront, leftBack, rightBack;
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(70.75,70.75,90);
    private boolean autoAlignEnabled = false;
    private boolean rightStickPressedLast = false;
    private boolean dpadLeftPressedLast = false;
    private boolean dpadRightPressedLast = false;

    private int selectedHive = 0;

    private final double HIVE_1_X = 57.85;
    private final double HIVE_1_Y = 82.62;

    private final double HIVE_2_X = 57.67;
    private final double HIVE_2_Y = 56.08;

    private double targetHeading = 0;
    private DcMotorEx flywheel;
    private ServoImplEx servoLeft, servoRight;

    private ServoImplEx scooper;


    private DcMotorEx leftTransfer, rightTransfer;
    private DcMotorEx intake;

    private boolean isPollen = true;
    private boolean bPressedLast = false;

    private boolean launcherOn = true;
    private double launchPower = 1070;

    private final double pollenServoPos = 0.70;
    private final double nectarServoPos = 0.5;
    private final double initServoPos = 0.3;

    private final double scooperStartPos = 0.29;
    private final double scooperOnePos = 0.48;



    private final double scooperTwoPos = 0.67;

    private final double scooperThreePos = 0.78;

    private final double scooperFourPos = 0.93;


    private final double POWER_STEP = 10;
    private final long ADJUST_DELAY_MS = 120;
    private long lastAdjustTime = 0;
    private boolean yPressedLast = false;

    private boolean isShooting = false;

    private boolean intakeMotorsOn = false;
    private boolean xPressedLast = false;
    private ColorSensor colorSensor;
    //private VoltageSensor voltageSensor;

    private double red, green, blue;
    private double normalizedRed, normalizedGreen, normalizedBlue;

    private String detectedColor = "NONE";
    private String candidateColor = "NONE";
    private String sensorColorNow = "NONE";
    private long lastValidColorTime = 0;
    private long lastTelemetryTime = 0;
    private final long TELEMETRY_INTERVAL_MS = 100;

    private int matchingColorReadings = 0;

    private final int REQUIRED_COLOR_READINGS = 1;
    private final double MIN_COLOR_VALUE = 30;
    @Override
    public void runOpMode() {
        initHardware();
        telemetry.addData("Status", "Ready");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {


            handleDriving();
            handleLauncherPowerAdjust();
            handleLaunchSequence();
            handleIntakeMotorsToggle();
            handleSwitch();
            launch();
            sendTelemetry();
        }

    }

    private void initHardware() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        leftBack  = hardwareMap.get(DcMotorEx.class, "leftBack");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");

        leftFront.setDirection(DcMotorEx.Direction.REVERSE);
        leftBack.setDirection(DcMotorEx.Direction.REVERSE);

        leftFront.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        intake = hardwareMap.get(DcMotorEx.class,"intake");
        flywheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients pidf = new PIDFCoefficients(14,0,0,20.17037037037037037);
        flywheel.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,pidf);


        servoLeft = hardwareMap.get(ServoImplEx.class, "servoLeft");
        servoRight = hardwareMap.get(ServoImplEx.class, "servoRight");
        servoRight.setDirection(ServoImplEx.Direction.REVERSE);

        leftTransfer = hardwareMap.get(DcMotorEx.class, "leftTransfer");
        rightTransfer = hardwareMap.get(DcMotorEx.class, "rightTransfer");
        rightTransfer.setDirection(DcMotorSimple.Direction.REVERSE);

        scooper = hardwareMap.get(ServoImplEx.class, "scooper");
        colorSensor = hardwareMap.get(ColorSensor.class, "colorSensor");

       // voltageSensor = hardwareMap.get(VoltageSensor.class,"Control hub");






        // Default starting positions
        servoLeft.setPosition(pollenServoPos);
        servoRight.setPosition(pollenServoPos);
        intakeMotorsOn = true;
        scooper.setPosition(scooperStartPos);

        // Separate processors to track each color range


        //drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
    }

    // 1. Put these at the top of your OpMode class (outside handleDriving)
    private double speedScale = 1.0;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    // 2. Replace your existing method with this one
    private void handleDriving() {

        boolean rightStick = gamepad1.right_stick_button;
        boolean dpadLeft = gamepad1.dpad_left;
        boolean dpadRight = gamepad1.dpad_right;

        if (rightStick && !rightStickPressedLast) {
            autoAlignEnabled = !autoAlignEnabled;
        }

        if (dpadLeft && !dpadLeftPressedLast) {
            selectedHive = 0;
        }

        if (dpadRight && !dpadRightPressedLast) {
            selectedHive = 1;
        }

        rightStickPressedLast = rightStick;
        dpadLeftPressedLast = dpadLeft;
        dpadRightPressedLast = dpadRight;

        double forward = -gamepad1.left_stick_y;
        double lateral = -(gamepad1.right_trigger - gamepad1.left_trigger);
        double turn = -gamepad1.right_stick_x;

        DrivePowers powers = new DrivePowers(forward, lateral, turn);

        if (autoAlignEnabled) {

            if (Math.abs(turn) > 0.12) {
                autoAlignEnabled = false;
            } else {

                double targetX = selectedHive == 0 ? HIVE_1_X : HIVE_2_X;
                double targetY = selectedHive == 0 ? HIVE_1_Y : HIVE_2_Y;

                targetHeading = Math.atan2(
                        targetY - follower.pose().y(),
                        targetX - follower.pose().x()
                );

                powers = ManualDrive.headingLock(
                        follower,
                        Constants.headingController,
                        powers,
                        targetHeading
                );
            }
        }

        follower.manual(powers);
        follower.update();

        if (gamepad1.a) {
            follower.setPose(startPose);
        }
        //        double y = -gamepad1.left_stick_y;      // forward/back
//        double r = gamepad1.right_stick_x;      // rotation
//
//        double x = gamepad1.right_trigger - gamepad1.left_trigger;
//        x *= 0.6;
//
//        double fl = y + x + r;
//        double bl = y - x + r;
//        double fr = y - x - r;
//        double br = y + x - r;
//
//        // Normalize so nothing exceeds 1
//        double max = Math.max(
//                Math.max(Math.abs(fl), Math.abs(bl)),
//                Math.max(Math.abs(fr), Math.abs(br))
//        );
//
//        if (max > 1.0) {
//            fl /= max;
//            bl /= max;
//            fr /= max;
//            br /= max;
//        }
//
//        if (gamepad1.a && gamepad1.dpad_up && !lastDpadUp) {
//            speedScale = Math.min(1.0, speedScale + 0.1);
//        }
//
//
//        if (gamepad1.a && gamepad1.dpad_down && !lastDpadDown) {
//            speedScale = Math.max(0.1, speedScale - 0.1);
//        }
//
//
//        lastDpadUp = gamepad1.dpad_up;
//        lastDpadDown = gamepad1.dpad_down;
//
//
//
//        leftFront.setPower(fl * speedScale);
//        leftBack.setPower(bl * speedScale);
//        rightFront.setPower(fr * speedScale);
//        rightBack.setPower(br * speedScale);
    }

    private void handleLauncherPowerAdjust() {
        long now = System.currentTimeMillis();
        if (now - lastAdjustTime < ADJUST_DELAY_MS) return;

        if (gamepad1.right_bumper) {
            launchPower += POWER_STEP;
            lastAdjustTime = now;
        }
        if (gamepad1.left_bumper) {
            launchPower -= POWER_STEP;
            lastAdjustTime = now;
        }
    }

    private void launch() {
        double p = launcherOn ? launchPower : 0;
        //double voltage = voltageSensor.getVoltage();
        flywheel.setVelocity(p);
        //scooper.setPosition(0.75);
    }

    private void handleIntakeMotorsToggle() {
        if (gamepad1.x && !xPressedLast) {
            intakeMotorsOn = !intakeMotorsOn;
        }
        intake.setPower(intakeMotorsOn ? 1 : 0);
        rightTransfer.setPower(intakeMotorsOn ? 0.65 : 0);
        leftTransfer.setPower(intakeMotorsOn ? 0.65 : 0);
        xPressedLast = gamepad1.x;
    }

    private void handleLaunchSequence() {
        boolean b = gamepad1.b;

        if (b && !bPressedLast && !isShooting) {

            new Thread(() -> {
                try {

                    isShooting = true;
                    launchPower -=50;
                    scooper.setPosition(scooperOnePos);
                    sleepQuiet(1000);
                    scooper.setPosition(scooperTwoPos);
                    launchPower +=50;
                    sleepQuiet(1000);
                    launchPower +=50;
                    scooper.setPosition(scooperThreePos);
                    sleepQuiet(1000);
                    launchPower -=50;
                    scooper.setPosition(scooperFourPos);
                    sleepQuiet(220);
                    //launcherOn = false;
                    scooper.setPosition(scooperStartPos);
                } finally {
                    isShooting = false;
                }
            }).start();
        }

        bPressedLast = b;
        if(gamepad1.dpadUpWasPressed()){
            new Thread(() -> {
                try {
                    scooper.setPosition(scooperFourPos);
                    sleepQuiet(820);
                    scooper.setPosition(scooperStartPos);

                } finally {
                    isShooting = false;
                }
            }).start();
        }






    }
    private void sleepQuiet(long ms) {
        try { Thread.sleep(ms); } catch (Exception ignored) {}
    }


    private String readDetectedColor() {
        red = colorSensor.red();
        green = colorSensor.green();
        blue = colorSensor.blue();

        double total = red + green + blue;

        if (total < MIN_COLOR_VALUE) {
            normalizedRed = 0;
            normalizedGreen = 0;
            normalizedBlue = 0;
            return "NONE";
        }

        normalizedRed = red / total;
        normalizedGreen = green / total;
        normalizedBlue = blue / total;

        if (normalizedRed > 0.23 &&
                normalizedGreen > 0.43 &&
                normalizedBlue < 0.3) {
            return "YELLOW";
        }

        if (normalizedRed > 0.25 &&
                normalizedGreen < 0.41 &&
                normalizedBlue < 0.35) {
            return "RED";
        }

        if (normalizedBlue > 0.40 &&
                normalizedRed < 0.18 &&
                normalizedGreen < 0.38) {
            return "BLUE";
        }

        return "NONE";
    }



    private void handleSwitch() {
//        String currentColor = readDetectedColor();
//        sensorColorNow = currentColor;
//
//        if (currentColor.equals("NONE")) {
//            return;
//        }
//
//        detectedColor = currentColor;
//        lastValidColorTime = System.currentTimeMillis();

//        if (currentColor.equals("YELLOW")) {
//            if (!isPollen || servoLeft.getPosition() != pollenServoPos) {
//                isPollen = true;
//                servoLeft.setPosition(pollenServoPos);
//                servoRight.setPosition(pollenServoPos);
//            }
//        } else if (currentColor.equals("RED") ||
//                currentColor.equals("BLUE")) {
//            if (isPollen || servoLeft.getPosition() != nectarServoPos) {
//                isPollen = false;
//                servoLeft.setPosition(nectarServoPos);
//                servoRight.setPosition(nectarServoPos);
//            }
//        }
        boolean y = gamepad1.y;
        if (y && !yPressedLast) {
            isPollen = !isPollen;
        }
        yPressedLast = y;
        if(isPollen){
            servoLeft.setPosition(pollenServoPos);
            servoRight.setPosition(pollenServoPos);
        } else {
            servoLeft.setPosition(nectarServoPos);
            servoRight.setPosition(nectarServoPos);
        }
//        candidateColor = currentColor;
//        matchingColorReadings = 1;
    }

    private void sendTelemetry() {
        telemetry.addData("Drivetrain speed:", rightBack.getPower());
        telemetry.addData("Speed scale:", speedScale);
        telemetry.addData("Current position",follower.pose());
        telemetry.addLine("==========");
        telemetry.addData("Auto Align", autoAlignEnabled);
        telemetry.addData("Selected Hive", selectedHive == 0 ? "Hive 1" : "Hive 2");
        telemetry.addData("Target Heading", Math.toDegrees(targetHeading));
        telemetry.addData("Current Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addLine("=============");



        telemetry.addData("Launcher Velocity:", flywheel.getVelocity());
        telemetry.addData("Flywheel Power:",flywheel.getPower());
        telemetry.addData("Launcher Power:",launchPower);

        telemetry.addData("Intake Power:", intake.getPower());
        telemetry.addData("Transfer Power:",leftTransfer.getPower());
        telemetry.addData("Servo Left Position:", servoLeft.getPosition());
        telemetry.addData("Servo Right Position:", servoRight.getPosition());
        telemetry.addData("Scooper Position: ", scooper.getPosition());
        telemetry.addData("isShooting:",isShooting);
        telemetry.addLine("================");
        telemetry.addData("Current Sensor Color:", sensorColorNow);
        telemetry.addData("Last Valid Color:", detectedColor);
        telemetry.addData("Last Detection Age (ms):",
                lastValidColorTime == 0 ? -1 :
                        System.currentTimeMillis() - lastValidColorTime);
        telemetry.addData("RGB Total:", red + green + blue);
        telemetry.addData("Raw Red:", red);
        telemetry.addData("Raw Green:", green);
        telemetry.addData("Raw Blue:", blue);
        telemetry.addData("Normalized Red:", normalizedRed);
        telemetry.addData("Normalized Green:", normalizedGreen);
        telemetry.addData("Normalized Blue:", normalizedBlue);


        //telemetry.addLine("||||||||");

        telemetry.update();
    }
}
