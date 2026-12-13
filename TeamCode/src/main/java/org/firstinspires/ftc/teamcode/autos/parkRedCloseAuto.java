package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "close auto")
public class parkRedCloseAuto extends OpMode {
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    // our poses
    private final Pose startPose = p.of(-12, -63, 90);
    private final Pose park = p.of(-31, -62, 90);

    // preset positions
    private double left = Math.toRadians(180);
    private double right = Math.toRadians(0);
    private double up = Math.toRadians(90);
    private double down = Math.toRadians(-90);

    private Path park() {
        return line(startPose, park).linear(startPose, park);
    }

    @Override
    public void init() {

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
    }

    @Override
    public void start() {
        schedule(follow(follower, park()));
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }
}
