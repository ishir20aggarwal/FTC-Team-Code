package org.firstinspires.ftc.teamcode.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.turtletracerlib.auto.Alliance;
import com.turtletracerlib.auto.AutoContext;

import java.io.IOException;


@Autonomous(name = "RED-Team", group = "Autonomous")
public class RedTeamAuto extends LinearOpMode {

        @Override
        public void runOpMode() throws InterruptedException {
            Scheduler.reset();

            RobotHardware robot = new RobotHardware(hardwareMap); // Adjust if your RobotHardware constructor differs
            Follower follower = Constants.create(hardwareMap); // Adjust to match how your other autos create Follower
//        AutoContext ctx = AutoContext.forAlliance(Alliance.RED,Alliance.RED);
            Alliance selectedAlliance = Alliance.RED; // Default

            // Init loop: runs until you press Play on the Driver Hub
            while (!isStarted() && !isStopRequested()) {
                if (gamepad1.b) {
                    selectedAlliance = Alliance.RED;
                } else if (gamepad1.x) {
                    selectedAlliance = Alliance.BLUE;
                }

                telemetry.addData("Selected Alliance", selectedAlliance);
                telemetry.addLine("Press B for RED, X for BLUE");
                telemetry.update();
                robot.servoLeft.setPosition(robot.pollenServoPos);
                robot.servoRight.setPosition(robot.pollenServoPos);
            }

            if (isStopRequested()) return;

            // Build and schedule the auto using the alliance you picked
            AutoContext ctx = AutoContext.forAlliance(Alliance.RED,selectedAlliance); // Use the valid method you found for AutoContext
            try {
                new Red_Team(follower, robot, hardwareMap, ctx).command().schedule();
            } catch (IOException e) {
                throw new RuntimeException(e);
            }
            try {
                new Red_Team(follower, robot, hardwareMap, ctx).command().schedule();
            } catch (IOException e) {
                throw new RuntimeException(e);
            }

            waitForStart();


            while (opModeIsActive() && !isStopRequested()) {
                follower.update();
                Scheduler.execute();
                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", follower.pose().heading());

                if (follower.currentPath() != null) {
                    telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path number", follower.pathIndex());
                }
                telemetry.update();
            }
        }
    }

