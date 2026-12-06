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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "DriveAuto_20261128", group = "Autonomous")
public class DriveAuto_20261128 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55.4702, 14.7108, 90);
    private final Pose path1 = poseFactory.of(12.0268, 46.596, 180);
    private final Pose path1Control1 = poseFactory.of(19.1926, 26.828, 0);
    private final Pose path1Control2 = poseFactory.of(25.2006, 49.4653, 0);
    private final Pose point2Start = poseFactory.of(12.0268, 46.596, 180);
    private final Pose point2 = poseFactory.of(58.3455, 117.9125, 270);
    private final Pose point2Control1 = poseFactory.of(29.5238, 62.9456, 0);
    private final Pose point2Control2 = poseFactory.of(10.7343, 103.263, 0);
    private final Pose point3Start = poseFactory.of(58.3455, 117.9125, 180);
    private final Pose point3 = poseFactory.of(47.4546, 130.2514, 90);
    private final Pose point3Control1 = poseFactory.of(46.3036, 122.3832, 0);
    private final Pose point4Start = poseFactory.of(47.4546, 130.2514, 90);
    private final Pose point4 = poseFactory.of(8.5799, 117.3058, 0);
    private final Pose point4Control1 = poseFactory.of(29.938, 113.4017, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4())
        );
    }

    @Override
    public void runOpMode() {
//        DcMotor pollenShooter = hardwareMap.dcMotor.get("shooterPollenMotor");
//        DcMotor nectarShooter = hardwareMap.dcMotor.get("shooterNectarMotor");
//        nectarShooter.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotor intakeMotor = hardwareMap.dcMotor.get("intakeMotor");
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        DcMotor transportMotor = hardwareMap.dcMotor.get("transportMotor");
        transportMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
//            pollenShooter.setPower(0.85);
        intakeMotor.setPower(0.8);
        sleep(1000);
        transportMotor.setPower(1);
        sleep(3000);
        transportMotor.setPower(0);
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
        return Paths.curve(start, path1Control1, path1Control2, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2Control2, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }
}
