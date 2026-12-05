package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.LazyImu;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.util.Util;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.BatteryChecker;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.lib.ChassisController;
import org.firstinspires.ftc.teamcode.lib.HardwareUtil;

import java.lang.Math;
import java.util.Locale;


@TeleOp(name = "Tank controller")
//The primary TeleOp mode

public class Tank extends LinearOpMode {
    private DcMotor backLeftMotor = null;
    private DcMotor backRightMotor = null;
    private DcMotor frontLeftMotor = null;
    private DcMotor frontRightMotor = null;
    private double drivePower = 1;

    private ChassisController chassisController = new ChassisController(this);
    @Override
    public void runOpMode() {
        telemetry.addData("Status", "Init");
        telemetry.update();

        backLeftMotor = HardwareUtil.getBackLeftMotor(hardwareMap);
        backRightMotor = HardwareUtil.getBackRightMotor(hardwareMap);
        frontLeftMotor = HardwareUtil.getFrontLeftMotor(hardwareMap);
        frontRightMotor = HardwareUtil.getFrontRightMotor(hardwareMap);

        chassisController.init();
        //Initiates controllers. Drive motor configurations are done by the chassisController and are not repeated here.

        waitForStart();
        while (opModeIsActive()) {
            // Prevents divison by zero if both sticks are idle
            double left_mag = Math.max(0.0000000001, Math.sqrt(gamepad1.left_stick_y * gamepad1.left_stick_y + gamepad1.left_stick_x * gamepad1.left_stick_x));
            double right_mag = Math.max(0.0000000001, Math.sqrt(gamepad1.right_stick_y * gamepad1.right_stick_y + gamepad1.right_stick_x * gamepad1.right_stick_x));
            double left_dir = Math.atan2(gamepad1.left_stick_y / left_mag, gamepad1.left_stick_x / left_mag);
            double right_dir = Math.atan2(gamepad1.right_stick_y / right_mag, gamepad1.right_stick_x / right_mag);
            left_dir = Math.round(left_dir / (Math.PI / 2)) * (Math.PI / 2);
            right_dir = Math.round(right_dir / (Math.PI / 2)) * (Math.PI / 2);
            // Round the direction of both joysticks to multiples of 90 degrees for ease of control

            // Drive = joystick Y, Strafe = joystick X
            double left_drive = -Math.sin(left_dir) * left_mag;
            double left_strafe = Math.cos(left_dir) * left_mag;
            double right_drive = -Math.sin(right_dir) * right_mag;
            double right_strafe = Math.cos(right_dir) * right_mag;

            double backLeftPower;
            double backRightPower;

            double frontLeftPower;
            double frontRightPower;

            backLeftPower = left_drive - left_strafe;
            frontLeftPower = left_drive + left_strafe;

            backRightPower = right_drive + right_strafe;
            frontRightPower = right_drive - right_strafe;

            backLeftPower = Range.clip(backLeftPower, -1.0, 1.0);
            frontLeftPower = Range.clip(frontLeftPower, -1.0, 1.0);

            backRightPower = Range.clip(backRightPower, -1.0, 1.0);
            frontRightPower = Range.clip(frontRightPower, -1.0, 1.0);

            backLeftMotor.setPower(backLeftPower * drivePower);
            frontLeftMotor.setPower(frontLeftPower * drivePower);

            backRightMotor.setPower(backRightPower * drivePower);
            frontRightMotor.setPower(frontRightPower * drivePower);

            if (gamepad1.dpad_right || gamepad1.dpad_down || gamepad1.dpad_left || gamepad1.dpad_up) {
                // Dpad override, uses code from joystick for diagonal movement. Not called if no gamepad inputs are made.
                double x_control = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
                double y_control = (gamepad1.dpad_up ? 1 : 0) - (gamepad1.dpad_down ? 1 : 0);

                double driveAngle = Math.atan2(x_control, y_control);
                double driveMagnitude = Math.sqrt(Math.pow(x_control, 2) + Math.pow(y_control, 2));

                chassisController.run(driveAngle, driveMagnitude, 0);
            }

            chassisController.updateOdometry();

            telemetry.addData("Left drive", left_drive);
            telemetry.addData("Left strafe", left_strafe);
            telemetry.addData("Right drive", right_drive);
            telemetry.addData("Right strafe", right_strafe);
            telemetry.addData("Left mag", left_mag);
            telemetry.addData("Right mag", right_mag);

            Pose2D pos = chassisController.getOdometry().getPosition();
            String data = String.format(Locale.US, "{X: %.3f, Y: %.3f, H: %.3f}", pos.getX(DistanceUnit.MM), pos.getY(DistanceUnit.MM), pos.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Position", data);
            String velocity = String.format(Locale.US,"{XVel: %.3f, YVel: %.3f, HVel: %.3f}", chassisController.getOdometry().getVelX(DistanceUnit.MM), chassisController.getOdometry().getVelY(DistanceUnit.MM), chassisController.getOdometry().getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
            telemetry.addData("Velocity", velocity);

            if (gamepad1.x) {
                break; //Killswitch
            }
        }
    }
}