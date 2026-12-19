package org.firstinspires.ftc.teamcode.lib;

import com.acmerobotics.roadrunner.ftc.LazyHardwareMapImu;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;

public class HardwareUtil {
    public static GoBildaPinpointDriver.EncoderDirection ENCODER_X_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public static GoBildaPinpointDriver.EncoderDirection ENCODER_Y_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public static final RevHubOrientationOnRobot ROBOT_ORIENTATION = new RevHubOrientationOnRobot(new Orientation(AxesReference.INTRINSIC, AxesOrder.ZXY, AngleUnit.DEGREES,-90f,30f,0f,0));
    public static final String IMU = "imu";
    public static final String ODOMETRY = "odometry";
    public static final String BACK_LEFT_MOTOR = "m2";
    public static final String BACK_RIGHT_MOTOR = "m0";
    public static final String FRONT_LEFT_MOTOR = "m3";
    public static final String FRONT_RIGHT_MOTOR = "m1";
    public static final double ODOMETRY_OFFSET_X = 11.5;
    public static final double ODOMETRY_OFFSET_Y = 23;
    public static DcMotorEx getBackLeftMotor(HardwareMap map){
        return map.get(DcMotorEx.class,BACK_LEFT_MOTOR);
    }
    public static DcMotorEx getBackRightMotor(HardwareMap map){
        return map.get(DcMotorEx.class,BACK_RIGHT_MOTOR);
    }
    public static DcMotorEx getFrontLeftMotor(HardwareMap map){
        return map.get(DcMotorEx.class,FRONT_LEFT_MOTOR);
    }
    public static DcMotorEx getFrontRightMotor(HardwareMap map){
        return map.get(DcMotorEx.class,FRONT_RIGHT_MOTOR);
    }
    public static LazyHardwareMapImu getLazyImu(HardwareMap map){
        return new LazyHardwareMapImu(map, IMU, ROBOT_ORIENTATION);
    }
    public static GoBildaPinpointDriver getOdometry(HardwareMap map){
        return map.get(GoBildaPinpointDriver.class, ODOMETRY);
    }
    public static void initOdometry(GoBildaPinpointDriver driver){
        driver.setOffsets(ODOMETRY_OFFSET_X,ODOMETRY_OFFSET_Y, DistanceUnit.MM);
        driver.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        driver.setEncoderDirections(ENCODER_X_DIRECTION, ENCODER_Y_DIRECTION);
        driver.resetPosAndIMU();
    }
    public static void initMotors(DcMotorEx frontLeft,DcMotorEx frontRight, DcMotorEx backLeft, DcMotorEx backRight){
        frontLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);
    }
}
