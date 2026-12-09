package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.teamcode.pedro.RobotHardware;

@Autonomous(name = "BLUE-NoFlowerSolo", group = "Autonomous")
public class BLUE_NoFlowerSolo extends LinearOpMode {

    private Follower follower;
    private RobotHardware robot;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(85.1842, 132.4142, 270);
    private final Pose path1 = poseFactory.of(131.4027, 122.1956, 90);
    private final Pose path1Control1 = poseFactory.of(98.8266, 105.0002, 0);
    private final Pose point2 = poseFactory.of(130.9492, 131.4011, 90);
    private final Pose point3 = poseFactory.of(131.6945, 122.855, 90);
    private final Pose point4 = poseFactory.of(131.233, 123.0914, 90);
    private final Pose point5 = poseFactory.of(130.5493, 131.88, 90);
    private final Pose point6 = poseFactory.of(131.7913, 132.3666, 90);
    private final Pose penStroke = poseFactory.of(81.498, 9.3461, 90);
    private final Pose penStrokeThrough1 = poseFactory.of(125.0554, 113.3289, 0);
    private final Pose penStrokeThrough2 = poseFactory.of(124.1162, 95.4865, 0);
    private final Pose penStrokeThrough3 = poseFactory.of(125.2647, 76.958, 0);
    private final Pose penStrokeThrough4 = poseFactory.of(126.5959, 58.4073, 0);
    private final Pose penStrokeThrough5 = poseFactory.of(122.5383, 42.7226, 0);
    private final Pose penStrokeThrough6 = poseFactory.of(107.451, 37.3844, 0);
    private final Pose penStrokeThrough7 = poseFactory.of(87.507, 30.9136, 0);
    private final Pose penStroke_2 = poseFactory.of(128.3315, 21.3254, 90);
    private final Pose penStroke_2Through1 = poseFactory.of(82.9934, 21.1237, 0);
    private final Pose penStroke_2Through2 = poseFactory.of(86.5615, 23.5577, 0);
    private final Pose penStroke_2Through3 = poseFactory.of(94.3524, 25.2345, 0);
    private final Pose penStroke_2Through4 = poseFactory.of(102.4215, 25.5587, 0);
    private final Pose penStroke_2Through5 = poseFactory.of(110.4306, 26.1691, 0);
    private final Pose penStroke_2Through6 = poseFactory.of(118.5109, 26.4123, 0);
    private final Pose penStroke_2Through7 = poseFactory.of(122.1957, 24.6141, 0);
    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> robot.flywheel.setVelocity(1050)),

                instant(() -> robot.intake.setPower(1)),
                instant(() -> robot.leftTransfer.setPower(0.5)),
                instant(() -> robot.rightTransfer.setPower(0.5)),
                instant(() -> robot.servoLeft.setPosition(0.64)),
                instant(() -> robot.servoRight.setPosition(0.64)),
                waitUntil(()->robot.flywheel.getVelocity()>950),
                launch(),
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, penStroke()),
                launch(),
                follow(follower, penStroke_2())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        robot = new RobotHardware(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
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

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }

    public Path penStroke() {
        return Paths.through(point6, penStrokeThrough1, penStrokeThrough2, penStrokeThrough3, penStrokeThrough4, penStrokeThrough5, penStrokeThrough6, penStrokeThrough7, penStroke).constant(penStroke);
    }

    public Path penStroke_2() {
        return Paths.through(penStroke, penStroke_2Through1, penStroke_2Through2, penStroke_2Through3, penStroke_2Through4, penStroke_2Through5, penStroke_2Through6, penStroke_2Through7, penStroke_2).constant(penStroke_2);
    }

    public Command launch(){
        return sequential(
                instant(() -> robot.scooper.setPosition(0.45)),
                instant(() -> robot.launchPower -=50),
        instant(() -> robot.scooper.setPosition(0.47)),
        instant(() -> waitMs(750)),
        instant(() -> robot.scooper.setPosition(0.65)),
        instant(() -> robot.launchPower +=50),
        instant(() -> waitMs(750)),
        instant(() -> robot.launchPower +=50),
        instant(() -> robot.scooper.setPosition(0.78)),
        instant(() -> waitMs(750)),
        instant(() -> robot.launchPower -=50),
        instant(() -> robot.scooper.setPosition(0.879)),
        instant(() -> waitMs(220)),
        //launcherOn = false;
                instant(() -> robot.scooper.setPosition(0.25))
        );
    }

}
