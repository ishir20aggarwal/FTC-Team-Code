package org.firstinspires.ftc.teamcode.teamcode.pedro;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.ServoImplEx;

public class RobotHardware {
    public DcMotorEx flywheel;
    public ServoImplEx servoLeft, servoRight;

    public ServoImplEx scooper;


    public DcMotorEx leftTransfer, rightTransfer;
    public DcMotorEx intake;

    public boolean isPollen = false;
    public boolean bPressedLast = false;

    public boolean launcherOn = false;
    public double launchPower = 1050;

    public final double pollenServoPos = 0.64;
    public final double nectarServoPos = 0.42;
    public final double initServoPos = 0.3;
    public RobotHardware(HardwareMap hardwareMap){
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






        // Default starting positions
        servoLeft.setPosition(initServoPos);
        servoRight.setPosition(initServoPos);
        scooper.setPosition(0.28);
    }
}

