package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@TeleOp(name = "FiveTurnServoTest")
public class FiveTurnServoTest extends LinearOpMode {

    static final double FULL_RANGE_DEG = 1800.0;   // 5 turns
    static final double CENTER = 0.5;              // middle of travel (2.5 turns)

    ServoImplEx arm;

    double degToPos(double degreesFromCenter) {
        return CENTER + degreesFromCenter / FULL_RANGE_DEG;
    }

    @Override
    public void runOpMode() {
        arm = hardwareMap.get(ServoImplEx.class, "stinger");
        arm.setPwmRange(new PwmControl.PwmRange(500, 2500)); // match goBILDA's full range

        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) arm.setPosition(0.470);  // open
            if (gamepad1.b) arm.setPosition(0.525);   // close
            if (gamepad1.x) arm.setPosition(CENTER);         // home

            telemetry.addData("pos", arm.getPosition());
            telemetry.update();
        }
    }
}