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

@Autonomous(name = "DriveAuto_20261212_opposite", group = "Autonomous")
public class DriveAuto_20261212_opposite extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.0596, 131.2662, 270);
    private final Pose path1 = poseFactory.of(10.2608, 116.8824, 0);
    private final Pose path1Control1 = poseFactory.of(54.5151, 115.2376, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {

        DcMotor pollenShooter = hardwareMap.dcMotor.get("shooterPollenMotor");
        pollenShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        DcMotor nectarShooter = hardwareMap.dcMotor.get("shooterNectarMotor");
        nectarShooter.setDirection(DcMotorSimple.Direction.REVERSE);


        DcMotor intakeMotor = hardwareMap.dcMotor.get("intakeMotor");
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        DcMotor transportMotor = hardwareMap.dcMotor.get("transportMotor");
        transportMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());
        double intakePower = 0.6;
        double transportPower = 0.8;
        double pollenShooterPower = 0.55;
//        double nectarShooterPower = 0.61;
        pollenShooter.setPower(pollenShooterPower);
//        nectarShooter.setPower(nectarShooterPower);
        intakeMotor.setPower(intakePower);
        sleep(7000);
        transportMotor.setPower(transportPower);
        sleep(2000);
        transportMotor.setPower(0);
        pollenShooter.setPower(pollenShooterPower);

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
}
