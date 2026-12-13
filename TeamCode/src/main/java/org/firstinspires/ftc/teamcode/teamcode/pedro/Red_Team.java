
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
public class Red_Team {

    private final Follower follower;
    private final RobotHardware robot;
    private final AutoContext ctx; // The driver's alliance, for paths drawn for RED
    private final PoseFactory p = PoseFactory.degrees();

    // Poses
    private Pose startPoint;
    private Pose Path1;
    private Pose point2;
    private Pose point2_line1_control1;
    private Pose shootPose;

    // Path chains
    private Path startPointTOPath1;
    private Path Path1TOpoint2;
    private Path pathToShoot;
    private Path pathToPosea;
    private Pose shootPosea;


    public Red_Team(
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
        startPoint = p.of(61.797, 131.407, 270);
        Path1 = p.of(61.800, 131.400, 270);
        point2 = p.of(12.708, 118.040, 270);
        point2_line1_control1 = p.of(56.900, 102.414, 0.0);
        shootPose = p.of(42,119,308);
        shootPosea = p.of(61,127,270);

        follower.setPose(startPoint);
    }



    public void buildPaths() {
        startPointTOPath1 = line(startPoint, Path1).linear(
                Math.toRadians(270),
                Math.toRadians(270)
        );

        Path1TOpoint2 = curve(shootPose, p.of(56.900, 102.414, 0.0), point2).constant(
                Math.toRadians(270)
        );
        pathToShoot = line(shootPosea,shootPose).linear(
                Math.toRadians(270),
                Math.toRadians(308)
        );
        pathToPosea = line (startPoint,shootPosea).linear(
                Math.toRadians(270),
                Math.toRadians(270)
        );
    }



    public Command launch() {
        return Groups.sequential(
                Commands.waitMs(8500),
                Commands.instant(() -> {
                    robot.scooper.setPosition(0.45);
                    Commands.waitMs(750);
                    //robot.launchPower -= 50;
                    robot.scooper.setPosition(0.47);
                    Commands.waitMs(750);
                }),
                Commands.waitMs(1000),
                Commands.instant(() -> {
                    robot.scooper.setPosition(0.65);
                    Commands.waitMs(750);
                    //robot.launchPower += 50;
                }),
                Commands.waitMs(1000),
                Commands.instant(() -> {
                    //robot.launchPower += 50;
                    robot.scooper.setPosition(0.78);
                    Commands.waitMs(750);
                }),
                Commands.waitMs(1000),
                Commands.instant(() -> {
                    //robot.launchPower -= 50;
                    robot.scooper.setPosition(0.877);
                    Commands.waitMs(750);
                }),
                Commands.waitMs(250),
                Commands.instant(() -> robot.scooper.setPosition(0.25)),
                Commands.waitMs(250)
                );
    }

    public Command command() {
        buildPaths();
        return Groups.sequential(
                instant(() -> robot.intake.setPower(1)),
                instant(() -> robot.flywheel.setVelocity(980)),
                instant(() -> robot.leftTransfer.setPower(0.65)),
                instant(() -> robot.rightTransfer.setPower(0.65)),

                PedroCommands.follow(follower, pathToPosea),
                PedroCommands.follow(follower, pathToShoot),
                launch(),
                PedroCommands.follow(follower, Path1TOpoint2)


        );
    }
}
