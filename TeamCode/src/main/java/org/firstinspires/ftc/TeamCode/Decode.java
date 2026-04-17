package org.firstinspires.ftc.TeamCode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;


@TeleOp()
public class Decode extends OpMode {
    MechanumDriver mechanum_driver = new MechanumDriver();

    @Override
    public void init() {
        mechanum_driver.init(hardwareMap);
    }

    @Override
    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;

        mechanum_driver.drive(forward, strafe, rotate);
    }
}
