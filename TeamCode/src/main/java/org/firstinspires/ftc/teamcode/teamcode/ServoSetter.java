package org.firstinspires.ftc.teamcode.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Servo Setter", group = "Tuning")
public class ServoSetter extends LinearOpMode {
    //keep at 0 to initialize
    private Servo servoLeft;
    private Servo servoRight;

    private double minPosition = 0.0;
    private double maxPosition = 1.0;
    private double currentPosition = 0.1;



    @Override
    public void runOpMode() {
        // Initialize servos
        servoLeft = hardwareMap.get(Servo.class, "servoLeft");
        servoRight = hardwareMap.get(Servo.class, "servoRight");

        // Reverse right servo so they move in unison
        servoRight.setDirection(Servo.Direction.REVERSE);
        //servoLeft.setDirection(Servo.Direction.REVERSE);

        // Move to default center position
        setPosition(currentPosition);


        telemetry.addData("Status", "Switch to MainBiobuzz Now.");
        telemetry.update();


        waitForStart();

        while (opModeIsActive()) {

            // Telemetry
            telemetry.addData("Status", "Switch to MainBiobuzz Now.");
            telemetry.update();
        }
    }

    public void setPosition(double targetPosition) {
        currentPosition = Range.clip(targetPosition, minPosition, maxPosition);
        servoLeft.setPosition(currentPosition);
        servoRight.setPosition(currentPosition);
    }


}