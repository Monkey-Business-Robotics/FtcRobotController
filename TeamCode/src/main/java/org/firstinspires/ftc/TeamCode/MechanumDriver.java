package org.firstinspires.ftc.TeamCode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class MechanumDriver {
    private static DcMotor fl_motor;
    private static DcMotor fr_motor;
    private static DcMotor bl_motor;
    private static DcMotor br_motor;
    IMU imu;


    public void init(HardwareMap hw_map) {
        fl_motor = hw_map.dcMotor.get("fl_motor");
        fr_motor = hw_map.dcMotor.get("fr_motor");
        bl_motor = hw_map.dcMotor.get("bl_motor");
        br_motor = hw_map.dcMotor.get("br_motor");

        fl_motor.setDirection(DcMotor.Direction.REVERSE);
        bl_motor.setDirection(DcMotor.Direction.FORWARD);
        fr_motor.setDirection(DcMotor.Direction.REVERSE);
        br_motor.setDirection(DcMotor.Direction.REVERSE);

        fl_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fr_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bl_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        br_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void setPowers(double fl_Power, double fr_Power, double bl_Power, double br_Power) {
        double maxSpeed = 1.0;
        maxSpeed = Math.max(maxSpeed, Math.abs(fl_Power));
        maxSpeed = Math.max(maxSpeed, Math.abs(fr_Power));
        maxSpeed = Math.max(maxSpeed, Math.abs(bl_Power));
        maxSpeed = Math.max(maxSpeed, Math.abs(br_Power));

        fl_Power /= maxSpeed;
        fr_Power /= maxSpeed;
        bl_Power /= maxSpeed;
        br_Power /= maxSpeed;

        fl_motor.setPower(fl_Power);
        fr_motor.setPower(fr_Power);
        bl_motor.setPower(bl_Power);
        br_motor.setPower(br_Power);


    }

    public void drive(double forward, double right, double rotate) {
        double fl_Power = forward + right + rotate;
        double fr_Power = forward - right - rotate;
        double bl_Power = forward - right + rotate;
        double br_Power = forward + right - rotate;

        setPowers(fl_Power, fr_Power, bl_Power, br_Power);
    }



}