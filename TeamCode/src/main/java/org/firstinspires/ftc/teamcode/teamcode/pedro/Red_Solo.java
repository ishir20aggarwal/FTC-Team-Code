
package org.firstinspires.ftc.teamcode.teamcode.pedro;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.turtletracerlib.auto.Alliance;
import com.turtletracerlib.auto.AutoContext;
import com.turtletracerlib.auto.AutoSelection;
import com.turtletracerlib.auto.MirrorPolicy;
import java.io.IOException;


public class Red_Solo {

    private final Follower follower;
    private final RobotHardware robot;
    private final AutoContext ctx; // The driver's alliance, for paths drawn for RED
    private final PoseFactory p = PoseFactory.degrees();

    // Poses
    private Pose startPoint;
    private Pose point1;
    private Pose point1_line0_control1;
    private Pose point2;
    private Pose point3;
    private Pose point4;
    private Pose point5;
    private Pose point6;
    private Pose point7;
    private Pose point7_line6_control1;
    private Pose point8;
    private Pose point8_line7_control1;
    private Pose shootPoint;

    // Path chains
    private Path startPointTOpoint1;
    private Path point1TOpoint2;
    private Path point2TOpoint3;
    private Path point3TOpoint4;
    private Path point4TOpoint5;
    private Path point5TOpoint6;
    private Path point6TOpoint7;
    private Path point7TOpoint8;
    private Path startToShoot;

    public Red_Solo(
            final Follower follower,
            final RobotHardware robot,
            HardwareMap hw,
            AutoContext autoContext
    ) throws IOException {
        this.follower = follower;
        this.robot = robot;
        // Drawn for the red alliance, and mirrored when the driver picks the other one.
        this.ctx = autoContext
                .drawnFor(Alliance.RED)
                .mirroring(MirrorPolicy.FOLLOW_ALLIANCE);
        AutoSelection.record(ctx); // The alliance it runs for, and whether it's mirrored, for TeleOp

        // Load poses
        // Load poses
        startPoint = ctx.pose(p.of(57.7, 10, 90));
        shootPoint = ctx.pose(p.of(24,24,0));
        point1 = ctx.pose(p.of(22.015, 36.340, 270));
        point1_line0_control1 = ctx.pose(p.of(48.957, 28.314, 0.0));
        point2 = ctx.pose(p.of(12.987, 17.70, 270));
        point3 = ctx.pose(p.of(10.687, 20.5, 270));
        point4 = ctx.pose(p.of(10.987, 17.70, 270));
        point5 = ctx.pose(p.of(10.687, 20.5, 270));
        point6 = ctx.pose(p.of(10.987, 17.70, 270));
        point7 = ctx.pose(p.of(17.663, 93.805, 270));
        point7_line6_control1 = ctx.pose(p.of(27.09, 118.07, 0.0));
        point8 = ctx.pose(p.of(18.4, 97, 275));
        point8_line7_control1 = ctx.pose(p.of(42.295, 100.716, 0.0));


        follower.setPose(startPoint);
    }

    public void buildPaths() {
        startPointTOpoint1 = curve(
                startPoint,
                point1_line0_control1,
                point1
        ).linear(ctx.heading(Math.toRadians(90)), ctx.heading(Math.toRadians(265)));

        point1TOpoint2 = line(point1, point2).linear(
                ctx.heading(Math.toRadians(265)),
                ctx.heading(Math.toRadians(265))
        );

        point2TOpoint3 = line(point2, point3).linear(
                ctx.heading(Math.toRadians(265)),
                ctx.heading(Math.toRadians(270))
        );

        point3TOpoint4 = line(point3, point4).constant(
                ctx.heading(Math.toRadians(270))
        );

        point4TOpoint5 = line(point4, point5).reverseTangent();

        point5TOpoint6 = line(point5, point6).tangent();

        point6TOpoint7 = line(point6, point7).linear(
                ctx.heading(Math.toRadians(275)),
                ctx.heading(Math.toRadians(275))
        );

        point7TOpoint8 = line(point7, point8).linear(
                ctx.heading(Math.toRadians(275)),
                ctx.heading(Math.toRadians(275))
        );
        startToShoot = line(startPoint,shootPoint).linear(
                ctx.heading(Math.toRadians(90)),
                ctx.heading(Math.toRadians(39))
        );

    }

    public Command launch() {
        return Groups.sequential(
                Commands.waitMs(3500),
                Commands.instant(() -> {
                    robot.scooper.setPosition(0.45);
                    Commands.waitMs(750);
                    //robot.launchPower -= 50;
                    robot.scooper.setPosition(0.47);
                    Commands.waitMs(750);
                }),
                Commands.waitMs(1200),
                Commands.instant(() -> {
                    robot.scooper.setPosition(0.65);
                    Commands.waitMs(750);
                    //robot.launchPower += 50;
                }),
                Commands.waitMs(1200),
                Commands.instant(() -> {
                    //robot.launchPower += 50;
                    robot.scooper.setPosition(0.78);
                    Commands.waitMs(750);
                }),
                Commands.waitMs(1200),
                Commands.instant(() -> {
                    //robot.launchPower -= 50;
                    robot.scooper.setPosition(0.873);
                    Commands.waitMs(750);
                }),
                Commands.waitMs(350),
                Commands.instant(() -> robot.scooper.setPosition(0.25)),
                Commands.waitMs(250)
        );
    }

    public Command command() {
        buildPaths();
        return Groups.sequential(
                instant(() -> robot.intake.setPower(1)),
                instant(() -> robot.servoLeft.setPosition(robot.pollenServoPos)),
                instant(() -> robot.servoRight.setPosition(robot.pollenServoPos)),

                instant(() -> robot.flywheel.setVelocity(960)),
                instant(() -> robot.leftTransfer.setPower(0.65)),
                instant(() -> robot.rightTransfer.setPower(0.65)),
                PedroCommands.follow(follower,startToShoot),
                launch(),
                PedroCommands.follow(follower, startPointTOpoint1),
                PedroCommands.follow(follower, point1TOpoint2),
                PedroCommands.follow(follower, point2TOpoint3),
                PedroCommands.follow(follower, point3TOpoint4),
                PedroCommands.follow(follower, point4TOpoint5),
                PedroCommands.follow(follower, point5TOpoint6),
                PedroCommands.follow(follower, point6TOpoint7)

                //PedroCommands.follow(follower, point7TOpoint8)

        );
    }
}