package org.firstinspires.ftc.teamcode.lib;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.acmerobotics.roadrunner.ftc.LazyHardwareMapImu;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import java.lang.Math;


public class ChassisController {
    // How strong the motors are
    private static final double DRIVE_POWER = 1;
    // How much turn interacts with movement inputs if both are pressed. Higher turn weights will take precedent over lateral movement.
    private static final double TURN_WEIGHT = 1;

    private final LinearOpMode opMode;
    private DcMotorEx backLeftMotor = null;
    private DcMotorEx backRightMotor = null;
    private DcMotorEx frontLeftMotor = null;
    private DcMotorEx frontRightMotor = null;
    private LazyHardwareMapImu imu = null;
    private GoBildaPinpointDriver odometry = null;
    public double backLeftPower;
    public double backRightPower;
    public double frontLeftPower;
    public double frontRightPower;

    public double backLeftVelocity;
    public double backRightVelocity;
    public double frontLeftVelocity;
    public double frontRightVelocity;

    public boolean useVelocity  = false;
    public double maxVelocity = 500;

    public static PIDFCoefficients coefficient = new PIDFCoefficients(0,0,0,0);
    public ChassisController(LinearOpMode opMode) {
        this.opMode = opMode;
    }
    public void init() {
        /// Initial setup for the motors. PIDF will be tuned
        backLeftMotor  = HardwareUtil.getBackLeftMotor(opMode.hardwareMap);
        backRightMotor = HardwareUtil.getBackRightMotor(opMode.hardwareMap);
        frontLeftMotor  = HardwareUtil.getFrontLeftMotor(opMode.hardwareMap);
        frontRightMotor = HardwareUtil.getFrontRightMotor(opMode.hardwareMap);
        imu = HardwareUtil.getLazyImu(opMode.hardwareMap);
        odometry = HardwareUtil.getOdometry(opMode.hardwareMap);
        HardwareUtil.initOdometry(odometry);

        backLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);
        frontLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        //RUN_WITHOUT_ENCODER
        //RUN_USING_ENCODER
        backLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        ((DcMotorEx) backLeftMotor).setMotorEnable();
        ((DcMotorEx) backRightMotor).setMotorEnable();
        ((DcMotorEx) frontLeftMotor).setMotorEnable();
        ((DcMotorEx) frontRightMotor).setMotorEnable();

        //((DcMotorEx) backLeftMotor).setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, coefficient);
        //((DcMotorEx) backRightMotor).setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, coefficient);
        //((DcMotorEx) frontLeftMotor).setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, coefficient);
        //((DcMotorEx) frontRightMotor).setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, coefficient);

        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        opMode.telemetry.addData("Status","Init ChassisControlller module");
    }
    public GoBildaPinpointDriver getOdometry(){return odometry;}
    public void updateOdometry(){
        odometry.update();
    }
    public void run(double moveAngle, double moveMagnitude, double turnPower) {
        if (turnPower == 0 && moveMagnitude == 0){
            /*backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);*/
        }else{
            /*backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);*/
        }
        // Accounts for a NaN move angle as a result of atan(0,0)
        if (Double.isNaN(moveAngle)){
            moveAngle = 0;
            moveMagnitude = 0;
        }
        // Simple trig, I hope
        backLeftPower = (Math.cos(moveAngle) - Math.sin(moveAngle)) * moveMagnitude;
        backRightPower = (Math.cos(moveAngle) + Math.sin(moveAngle)) * moveMagnitude;
        frontLeftPower = (Math.cos(moveAngle) + Math.sin(moveAngle)) * moveMagnitude;
        frontRightPower = (Math.cos(moveAngle) - Math.sin(moveAngle)) * moveMagnitude;

        double microPower = Math.max(Math.min(turnPower * 2, 1), turnPower);
        double reservePower = turnPower * 2 - microPower;
        backLeftPower += turnPower;
        frontLeftPower += turnPower;
        backRightPower -= turnPower;
        frontRightPower -= turnPower;

        // Due to naively applying turn power to motor, this block scales all motor down so that the highest powered motor is 1. Also applies drivePower.
        double magnitude = Math.max(Math.max(Math.max(Math.abs(backLeftPower), Math.abs(backRightPower)), Math.abs(frontLeftPower)), Math.abs(frontRightPower)) / DRIVE_POWER / (Math.abs(moveMagnitude) + Math.abs(turnPower));

        backLeftPower /= magnitude;
        frontLeftPower /= magnitude;
        backRightPower /= magnitude;
        frontRightPower /= magnitude;

        if (useVelocity){
            ((DcMotorEx) backLeftMotor).setVelocity(backLeftPower * maxVelocity, AngleUnit.DEGREES);
            ((DcMotorEx) frontLeftMotor).setVelocity(-frontLeftPower * maxVelocity, AngleUnit.DEGREES);
            ((DcMotorEx) backRightMotor).setVelocity(backRightPower * maxVelocity, AngleUnit.DEGREES);
            ((DcMotorEx) frontRightMotor).setVelocity(-frontRightPower  * maxVelocity, AngleUnit.DEGREES);
        }else {
            backLeftMotor.setPower(backLeftPower);
            frontLeftMotor.setPower(frontLeftPower);
            backRightMotor.setPower(backRightPower);
            frontRightMotor.setPower(frontRightPower);
        }

        backLeftPower = backLeftMotor.getPower();
        frontLeftPower = frontLeftMotor.getPower();
        backRightPower = backRightMotor.getPower();
        frontRightPower = frontRightMotor.getPower();

        backLeftVelocity = ((DcMotorEx) backLeftMotor).getVelocity(AngleUnit.DEGREES);
        backRightVelocity = ((DcMotorEx) backRightMotor).getVelocity(AngleUnit.DEGREES);
        frontLeftVelocity = ((DcMotorEx) frontLeftMotor).getVelocity(AngleUnit.DEGREES);
        frontRightVelocity = ((DcMotorEx) frontRightMotor).getVelocity(AngleUnit.DEGREES);
    }
}