package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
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
import com.qualcomm.robotcore.robot.Robot;

import org.firstinspires.ftc.teamcode.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.teamcode.pedro.RobotHardware;

@Autonomous(name = "RED-NoFlowerSolo", group = "Autonomous")
public class RED_NoFlowerSolo extends LinearOpMode {

    private Follower follower;
    private RobotHardware robot;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.1, 10.1, 90);
    private final Pose point1 = poseFactory.of(57.1, 10.1, 90);
    private final Pose point2Start = poseFactory.of(57.1, 10.1, 90);
    private final Pose point2 = poseFactory.of(13.2245, 23.3454, 270);
    private final Pose point2Control1 = poseFactory.of(48.9571, 31.3137, 0);
    private final Pose point3 = poseFactory.of(11.9793, 11.3037, 265);
    private final Pose point4 = poseFactory.of(12.8262, 23.7335, -93.8975);
    private final Pose point5 = poseFactory.of(11.9905, 11.0647, -93.7737);
    private final Pose point6Start = poseFactory.of(11.9905, 11.0647, 265);
    private final Pose point6 = poseFactory.of(46.5497, 118.8047, 275);
    private final Pose point6Control1 = poseFactory.of(18.9759, 81.6079, 0);
    private final Pose point7Start = poseFactory.of(46.5497, 118.8047, 275);
    private final Pose point7 = poseFactory.of(12.0208, 115.7697, 275);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> robot.flywheel.setVelocity(1050)),
                instant(() -> robot.intake.setPower(1)),
                instant(() -> robot.leftTransfer.setPower(0.5)),
                instant(() -> robot.rightTransfer.setPower(0.5)),
                launch(),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                launch(),
                follow(follower, path7())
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
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).tangent();
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }
    public Command launch(){
        return sequential(
                instant(() -> robot.scooper.setPosition(0.45)),
                instant(() -> robot.scooper.setPosition(0.65)),
                instant(() -> robot.scooper.setPosition(0.85)),
                instant(() -> robot.scooper.setPosition(0.25))
        );
    }
}
