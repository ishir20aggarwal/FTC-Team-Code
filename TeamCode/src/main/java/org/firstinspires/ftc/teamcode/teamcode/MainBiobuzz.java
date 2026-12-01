package org.firstinspires.ftc.teamcode.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import com.qualcomm.robotcore.hardware.ColorSensor;

@TeleOp(name="MainBiobuzz", group="TeleOp")
public class MainBiobuzz extends LinearOpMode {

    private DcMotorEx leftFront, rightFront, leftBack, rightBack;
    private DcMotorEx flywheel;
    private ServoImplEx servoLeft, servoRight;

    private ServoImplEx scooper;


    private DcMotorEx leftTransfer, rightTransfer;
    private DcMotorEx intake;

    private boolean isPollen = false;
    private boolean bPressedLast = false;

    private boolean launcherOn = true;
    private double launchPower = 1050;

    private final double pollenServoPos = 0.64;
    private final double nectarServoPos = 0.42;
    private final double initServoPos = 0.3;

    private final double POWER_STEP = 50;
    private final long ADJUST_DELAY_MS = 120;
    private long lastAdjustTime = 0;
    private boolean isShooting = false;

    private boolean intakeMotorsOn = false;
    private boolean xPressedLast = false;
    private ColorSensor colorSensor;

    private double red, green, blue;
    private double normalizedRed, normalizedGreen, normalizedBlue;

    private String detectedColor = "NONE";
    private String candidateColor = "NONE";

    private int matchingColorReadings = 0;

    private final int REQUIRED_COLOR_READINGS = 3;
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






        // Default starting positions
        servoLeft.setPosition(initServoPos);
        servoRight.setPosition(initServoPos);
        intakeMotorsOn = true;
        scooper.setPosition(0.28);

        // Separate processors to track each color range


        //drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
    }

    // 1. Put these at the top of your OpMode class (outside handleDriving)
    private double speedScale = 1.0;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    // 2. Replace your existing method with this one
    private void handleDriving() {
        double y = -gamepad1.left_stick_y;      // forward/back
        double r = gamepad1.right_stick_x;      // rotation

        double x = gamepad1.right_trigger - gamepad1.left_trigger;
        x *= 0.6;

        double fl = y + x + r;
        double bl = y - x + r;
        double fr = y - x - r;
        double br = y + x - r;

        // Normalize so nothing exceeds 1
        double max = Math.max(
                Math.max(Math.abs(fl), Math.abs(bl)),
                Math.max(Math.abs(fr), Math.abs(br))
        );

        if (max > 1.0) {
            fl /= max;
            bl /= max;
            fr /= max;
            br /= max;
        }

        if (gamepad1.a && gamepad1.dpad_up && !lastDpadUp) {
            speedScale = Math.min(1.0, speedScale + 0.1);
        }


        if (gamepad1.a && gamepad1.dpad_down && !lastDpadDown) {
            speedScale = Math.max(0.1, speedScale - 0.1);
        }


        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;



        leftFront.setPower(fl * speedScale);
        leftBack.setPower(bl * speedScale);
        rightFront.setPower(fr * speedScale);
        rightBack.setPower(br * speedScale);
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
                    scooper.setPosition(0.45);
                    sleepQuiet(500);
                    scooper.setPosition(0.65);
                    sleepQuiet(500);
                    scooper.setPosition(0.85 );
                    sleepQuiet(1000);
                    //launcherOn = false;
                    scooper.setPosition(0.25);
                } finally {
                    isShooting = false;
                }
            }).start();
        }

        bPressedLast = b;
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

        if (normalizedRed > 0.38 &&
                normalizedGreen > 0.32 &&
                normalizedBlue < 0.20) {
            return "YELLOW";
        }

        if (normalizedRed > 0.48 &&
                normalizedGreen < 0.32 &&
                normalizedBlue < 0.25) {
            return "RED";
        }

        if (normalizedBlue > 0.40 &&
                normalizedRed < 0.35 &&
                normalizedGreen < 0.40) {
            return "BLUE";
        }

        return "NONE";
    }



    private void handleSwitch() {
        String currentColor = readDetectedColor();

        if (currentColor.equals(candidateColor)) {
            matchingColorReadings++;
        } else {
            candidateColor = currentColor;
            matchingColorReadings = 1;
        }

        if (matchingColorReadings >= REQUIRED_COLOR_READINGS) {
            detectedColor = candidateColor;
        }

        if (detectedColor.equals("YELLOW")) {
            isPollen = true;
        } else if (detectedColor.equals("RED") ||
                detectedColor.equals("BLUE")) {
            isPollen = false;
        }
//        if (gamepad1.yWasPressed()) {
//            isPollen = true;
//        } else if(gamepad1.aWasPressed()){
//            isPollen = false;
//        }


        if (isPollen) {
            servoLeft.setPosition(pollenServoPos);
            servoRight.setPosition(pollenServoPos);
        } else {
            servoLeft.setPosition(nectarServoPos);
            servoRight.setPosition(nectarServoPos);
        }
    }

    private void sendTelemetry() {
        telemetry.addData("Drivetrain speed:", rightBack.getPower());
        telemetry.addData("Speed scale:", speedScale);
        telemetry.addLine("||||||||");


        telemetry.addData("Detected Color:", detectedColor);


        telemetry.addData("Launcher Velocity:", flywheel.getVelocity());
        telemetry.addData("Launcher Power:",flywheel.getPower());
        telemetry.addData("Intake Power:", intake.getPower());
        telemetry.addData("Transfer Power:",leftTransfer.getPower());
        telemetry.addData("Servo Left Position:", servoLeft.getPosition());
        telemetry.addData("Servo Right Position:", servoRight.getPosition());
        telemetry.addData("Scooper Position: ", scooper.getPosition());
        telemetry.addData("isShooting:",isShooting);
        telemetry.addLine("||||||||");
        telemetry.addData("Detected Color:", detectedColor);
        telemetry.addData("Candidate Color:", candidateColor);
        telemetry.addData("Matching Readings:", matchingColorReadings);
        telemetry.addLine("||||||||");
        telemetry.addData("Raw Red:", red);
        telemetry.addData("Raw Green:", green);
        telemetry.addData("Raw Blue:", blue);
        telemetry.addLine("||||||||");
        telemetry.addData("Normalized Red:", normalizedRed);
        telemetry.addData("Normalized Green:", normalizedGreen);
        telemetry.addData("Normalized Blue:", normalizedBlue);


        //telemetry.addLine("||||||||");

        telemetry.update();
    }
}