package org.firstinspires.ftc.TeamCode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name="Motor Test")
public class MotorTest extends OpMode {
    private DcMotor fl_motor;
    private DcMotor fr_motor;
    private DcMotor bl_motor;
    private DcMotor br_motor;

    @Override
    public void init() {

        fl_motor = hardwareMap.get(DcMotor.class, "fl_motor");
        fr_motor = hardwareMap.get(DcMotor.class, "fr_motor");
        bl_motor = hardwareMap.get(DcMotor.class, "bl_motor");
        br_motor = hardwareMap.get(DcMotor.class, "br_motor");

        // Typically, you reverse one side of the drivetrain
        fl_motor.setDirection(DcMotor.Direction.REVERSE);
        bl_motor.setDirection(DcMotor.Direction.FORWARD);
        fr_motor.setDirection(DcMotor.Direction.REVERSE);
        br_motor.setDirection(DcMotor.Direction.REVERSE);

        fl_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fr_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bl_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        br_motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void loop() {
        // Simple test: Hold 'A' to spin the front left motor
        if (gamepad1.a) {
            fl_motor.setPower(0.5);
        } else {
            fl_motor.setPower(0);
        }

        // Simple test: Hold 'B' to spin the front left motor
        if (gamepad1.b) {
            bl_motor.setPower(0.5);
        } else {
            bl_motor.setPower(0);
        }

        // Simple test: Hold 'X' to spin the front left motor
        if (gamepad1.x) {
            fr_motor.setPower(0.5);
        } else {
            fr_motor.setPower(0);
        }

        // Simple test: Hold 'Y' to spin the front left motor
        if (gamepad1.y) {
            br_motor.setPower(0.5);
        } else {
            br_motor.setPower(0);
        }


    }


}