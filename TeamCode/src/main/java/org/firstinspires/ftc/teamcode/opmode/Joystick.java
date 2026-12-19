package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.roadrunner.ftc.LazyImu;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.lib.ChassisController;
import org.firstinspires.ftc.teamcode.lib.HardwareUtil;

import java.lang.Math;



@TeleOp(name="Joystick controls")
//Alternative TeleOp mode

public class Joystick extends LinearOpMode {
    private final ChassisController chassisController = new ChassisController(this);
    @Override
    public void runOpMode() {
        waitForStart();
        chassisController.init();

        telemetry.addData("Status","Init joystick controller");
        telemetry.update();

        while (opModeIsActive()) {
            double x_control = gamepad1.left_stick_x + ((gamepad1.dpad_right?1:0)-(gamepad1.dpad_left?1:0));
            double y_control = gamepad1.left_stick_y + ((gamepad1.dpad_up?1:0)-(gamepad1.dpad_down?1:0));
            double turn  =  -gamepad1.right_stick_x;

            double driveAngle = Math.atan2(x_control, y_control);
            double driveMagnitude = Math.sqrt(Math.pow(x_control,2) + Math.pow(y_control,2));

            chassisController.run(driveAngle, driveMagnitude, turn);

            telemetry.addData("Motor angle", Math.toDegrees(driveAngle));
            telemetry.addData("Motor power", driveMagnitude);
            telemetry.addData("Turn", turn);

            //telemetry.addData("backright", chassisController.backRightPower);
            //telemetry.addData("backleft", chassisController.backLeftPower);
            //telemetry.addData("frontright", chassisController.frontRightPower);
            //telemetry.addData("frontleft", chassisController.frontLeftPower);

            //telemetry.addData("backLeftVelocity", String.valueOf(Math.round(chassisController.backLeftVelocity))+" degrees/s");
            //telemetry.addData("backRightVelocity", String.valueOf(Math.round(chassisController.backRightVelocity))+" degrees/s");
            //telemetry.addData("frontLeftVelocity", String.valueOf(Math.round(chassisController.frontLeftVelocity))+" degrees/s");
            //telemetry.addData("frontRighttVelocity", String.valueOf(Math.round(chassisController.frontRightVelocity))+" degrees/s");
            telemetry.addData("angle", String.valueOf(chassisController.getLocalizer().getPose().heading));
            telemetry.addData("pos", String.valueOf(chassisController.getLocalizer().getPose().position));


            telemetry.update();

            if (gamepad1.x) {
                break; //Killswitch
            }
        }
    }
}