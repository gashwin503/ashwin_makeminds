package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;
import org.firstinspires.ftc.teamcode.pedro.Constants;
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

@Autonomous(name = "FullDraftAuto", group = "Autonomous")
public class FullDraftAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(56, 8, 90);
    private final Pose path2 = poseFactory.of(56.0036, 20, 89.9829);
    private final Pose path3Start = poseFactory.of(56.0036, 20, 90);
    private final Pose path3 = poseFactory.of(22.7776, 12.296, 270);
    private final Pose path4 = poseFactory.of(18.6576, 8.3915, 270);
    private final Pose path5 = poseFactory.of(15.7597, 15.3529, 270);
    private final Pose point6 = poseFactory.of(13.0702, 8.3771, 270);
    private final Pose point7 = poseFactory.of(11.0439, 15.346, 270);
    private final Pose point8 = poseFactory.of(8.1287, 7.9152, 270);
    private final Pose point9Start = poseFactory.of(8.1287, 7.9152, 270);
    private final Pose point9 = poseFactory.of(46.6931, 118.3291, 90);
    private final Pose point9Control1 = poseFactory.of(31.0613, 124.625, 0);
    private final Pose point10 = poseFactory.of(46.4755, 133.5851, 90);
    private final Pose point11Start = poseFactory.of(46.4755, 133.5851, 90);
    private final Pose point11 = poseFactory.of(46.7074, 121.5639, 90);
    private final Pose point12Start = poseFactory.of(46.7074, 121.5639, 90);
    private final Pose point12 = poseFactory.of(60.4111, 133.139, 270);
    private final Pose point13Start = poseFactory.of(60.4111, 133.139, 270);
    private final Pose point13 = poseFactory.of(17.1362, 47.1424, 180);
    private final Pose point13Control1 = poseFactory.of(22.0745, 104.3539, 0);
    private final Pose point14 = poseFactory.of(8.6684, 47.0379, 180);
    private final Pose point15 = poseFactory.of(16.4914, 47.0694, 180);
    private final Pose point16Start = poseFactory.of(16.4914, 47.0694, 180);
    private final Pose point16 = poseFactory.of(56.6082, 8.3828, 90);
    private final Pose point17Start = poseFactory.of(56.6082, 8.3828, 90);
    private final Pose point17 = poseFactory.of(8.0515, 97.1742, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7()),
                follow(follower, path8()),
                follow(follower, path9()),
                follow(follower, path10()),
                follow(follower, path11()),
                follow(follower, path12()),
                follow(follower, path13()),
                follow(follower, path14()),
                follow(follower, path15()),
                follow(follower, path16()),
                follow(follower, path17())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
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
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.line(path1, path2).tangent();
    }

    public Path path3() {
        return Paths.line(path3Start, path3).linear(path3Start, path3);
    }

    public Path path4() {
        return Paths.line(path3, path4).constant(path4);
    }

    public Path path5() {
        return Paths.line(path4, path5).constant(path5);
    }

    public Path path6() {
        return Paths.line(path5, point6).constant(point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).constant(point7);
    }

    public Path path8() {
        return Paths.line(point7, point8).constant(point8);
    }

    public Path path9() {
        return Paths.curve(point9Start, point9Control1, point9).linear(point9Start, point9);
    }

    public Path path10() {
        return Paths.line(point9, point10).constant(point10);
    }

    public Path path11() {
        return Paths.line(point11Start, point11).linear(point11Start, point11);
    }

    public Path path12() {
        return Paths.line(point12Start, point12).linear(point12Start, point12);
    }

    public Path path13() {
        return Paths.curve(point13Start, point13Control1, point13).linear(point13Start, point13);
    }

    public Path path14() {
        return Paths.line(point13, point14).constant(point14);
    }

    public Path path15() {
        return Paths.line(point14, point15).constant(point15);
    }

    public Path path16() {
        return Paths.line(point16Start, point16).linear(point16Start, point16);
    }

    public Path path17() {
        return Paths.line(point17Start, point17).linear(point17Start, point17);
    }
}
