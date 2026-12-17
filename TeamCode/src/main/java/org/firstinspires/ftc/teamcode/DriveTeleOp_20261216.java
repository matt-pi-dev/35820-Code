package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import com.qualcomm.robotcore.hardware.Servo;

//if anyone ever reads this, this is for 2 drivers for lm2
// i personally dont agree with this, but the rest of the team(4 others) want to do it, so i cant really argue
// if we do worse than lm1, now you know one of the reasons
// -ml

@TeleOp(name = "DriveTeleOp_20261216")
public class DriveTeleOp_20261216 extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {


        DcMotor frontLeftMotor = hardwareMap.dcMotor.get("frontLeftMotor");
        DcMotor backLeftMotor = hardwareMap.dcMotor.get("backLeftMotor");
        DcMotor frontRightMotor = hardwareMap.dcMotor.get("frontRightMotor");
        DcMotor backRightMotor = hardwareMap.dcMotor.get("backRightMotor");

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotor pollenShooter = hardwareMap.dcMotor.get("shooterPollenMotor");
        pollenShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        DcMotor nectarShooter = hardwareMap.dcMotor.get("shooterNectarMotor");
        nectarShooter.setDirection(DcMotorSimple.Direction.REVERSE);


        DcMotor intakeMotor = hardwareMap.dcMotor.get("intakeMotor");
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        DcMotor transportMotor = hardwareMap.dcMotor.get("transportMotor");
        transportMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        Servo flowerServo = hardwareMap.servo.get("flowerServo");
        flowerServo.setDirection(Servo.Direction.REVERSE);
        flowerServo.setPosition(1);

        /*
         * IMPORTANT:
         * Replace these with your actual odometry pod offsets
         * once you measure them.
         */
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);

        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);


        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);

        pinpoint.resetPosAndIMU();

        double intakePower = 0.4;
        double transportPower = 0.8;
        double pollenShooterPower = 0.55;
        double nectarShooterPower = 0.6;
        double flowerServoPosition = flowerServo.getPosition();
        boolean intakeOn = false;
        boolean mode = true;

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        while (opModeIsActive()) {

            pinpoint.update();

            Pose2D position = pinpoint.getPosition();
            double heading = -position.getHeading(AngleUnit.RADIANS);

            double sense = 0.9;

            // Forward / backward
            //
            // NO negative sign here because this fixes the
            // reversed forward/backward you were experiencing.
            double y =  -gamepad1.left_stick_y * sense;
            // Strafe left / right
            double x =   gamepad1.left_stick_x * sense;
            // Rotate
            double rx = gamepad1.right_stick_x * (sense-0.05);

            double rotX =  x * Math.cos(-heading) + y * Math.sin(-heading);
            double rotY = -x * Math.sin(-heading) + y * Math.cos(-heading);

            // Compensate for mecanum strafing
            rotX *= 1.2;

            double denominator =
                    Math.max(
                            Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx),
                            1
                    );

            double frontLeftPower =  (rotY + rotX + rx) / denominator;
            double backLeftPower =   (rotY - rotX + rx) / denominator;
            double frontRightPower = (rotY - rotX - rx) / denominator;
            double backRightPower =  (rotY + rotX - rx) / denominator;

            frontLeftMotor.setPower(frontLeftPower);
            backLeftMotor.setPower(backLeftPower);
            frontRightMotor.setPower(frontRightPower);
            backRightMotor.setPower(backRightPower);
//byML
            if (gamepad1.rightBumperWasReleased()) {
                mode = !mode;
            }
            if (mode) {
                if (gamepad1.circleWasPressed()) {
                    pollenShooterPower += 0.01;
                    pollenShooter.setPower(pollenShooterPower);
                }
                if (gamepad1.triangleWasPressed()) {
                    pollenShooterPower -= 0.01;
                    pollenShooter.setPower(pollenShooterPower);
                }
            }
            if (mode == false) {
                if (gamepad1.circleWasPressed()) {
                    nectarShooterPower += 0.01;
                    nectarShooter.setPower(nectarShooterPower);
                }
                if (gamepad1.triangleWasPressed()) {
                    nectarShooterPower -= 0.01;
                    nectarShooter.setPower(nectarShooterPower);
                }
            }

            if (gamepad1.dpad_right || gamepad2.dpad_right) {
                intakeMotor.setPower(intakePower);
                intakeOn = true;
            }

            if (gamepad1.right_trigger > 0.2 || gamepad2.right_trigger > 0.2) {
                transportMotor.setPower(transportPower);
            }
            else {
                transportMotor.setPower(0);
            }

            if (gamepad1.left_bumper || gamepad2.left_bumper) {
                intakeMotor.setPower(-intakePower);
                transportMotor.setPower(-transportPower);
            }
            else if (intakeOn) {
                intakeMotor.setPower(intakePower);
            }
            else if (!intakeOn) {
                intakeMotor.setPower(0);
            }

            if (gamepad1.dpad_up || gamepad2.dpad_up) {
                pollenShooter.setPower(pollenShooterPower);
                nectarShooter.setPower(nectarShooterPower);
            }

            if (gamepad1.dpad_down || gamepad2.dpad_down) {
                transportMotor.setPower(0);
                intakeMotor.setPower(0);
                pollenShooter.setPower(0);
                nectarShooter.setPower(0);
                intakeOn = false;
            }

            if (gamepad1.right_bumper) {
                flowerServo.setPosition(0.5);
            }
            else {
                flowerServo.setPosition(1);
            }

            if (gamepad1.xWasReleased()) {
                flowerServoPosition += 0.1;
                flowerServo.setPosition(flowerServoPosition);
            }

            if (gamepad1.crossWasReleased()) {
                flowerServoPosition -= 0.1;
                flowerServo.setPosition(flowerServoPosition);
            }

            if (gamepad1.options) {
                pinpoint.resetPosAndIMU();
            }

            telemetry.addData("X", "%.1f mm", position.getX(DistanceUnit.MM));
            telemetry.addData("Y", "%.1f mm", position.getY(DistanceUnit.MM));
            telemetry.addData("Heading", "%.1f degrees", position.getHeading(AngleUnit.DEGREES));

            telemetry.addData("FrontLeft Motor Position", "%d", frontLeftMotor.getCurrentPosition());
            telemetry.addData("FrontRight Motor Position", "%d", frontRightMotor.getCurrentPosition());
            telemetry.addData("BackLeft Motor Position", "%d", backLeftMotor.getCurrentPosition());
            telemetry.addData("BackRight Motor Position", "%d", backRightMotor.getCurrentPosition());

            telemetry.addData("Intake Power", "%.1f", intakePower * 100);
//            telemetry.addData("Transport Power", "%.1f", transportPower * 100);
            telemetry.addData("Pollen Shooter Power", "%.1f", pollenShooterPower * 100);
            telemetry.addData("Nectar Shooter Power", "%.1f", nectarShooterPower * 100);
            telemetry.addData("IntakePwr", intakeMotor.getPower());
//            telemetry.addData("TransportPwr", transportMotor.getMode());
            telemetry.addData("PollenShooterPwr", pollenShooter.getPower());
            telemetry.addData("NectarShooterPwr", nectarShooter.getPower());
            telemetry.addData("mode", mode);
            telemetry.addData("servoPos", flowerServo.getPosition());
            telemetry.addData("setPos", flowerServoPosition);

            telemetry.update();
        }
    }
}


