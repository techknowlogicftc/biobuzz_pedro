package org.firstinspires.ftc.teamcode.opmodes.teleop;

import android.graphics.Color;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Ball Counter", group = "Sensor")
@Disabled
public class BallCounterTestTeleOp extends LinearOpMode {

    // ---- Tune these ----
    static final double BALL_IN_CM  = 3.0;   // closer than this = ball present
    static final double BALL_OUT_CM = 4.0;   // farther than this = ball gone
    static final double GONE_MS     = 150;   // must stay "gone" this long (holes in ball)
    static final int    MAX_BALLS   = 4;
    static final float  GAIN        = 4.5f;

    @Override
    public void runOpMode() {
        NormalizedColorSensor colorSensor = hardwareMap.get(NormalizedColorSensor.class, "color");
        DistanceSensor distSensor = (DistanceSensor) colorSensor;
        colorSensor.setGain(GAIN);

        int total = 0, yellow = 0, red = 0, blue = 0;
        boolean ballPresent = false;
        int yVotes = 0, rVotes = 0, bVotes = 0;
        ElapsedTime goneTimer = new ElapsedTime();
        float[] hsv = new float[3];

        telemetry.addLine("Ready. Press X to reset count.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double dist = distSensor.getDistance(DistanceUnit.CM);
            NormalizedRGBA c = colorSensor.getNormalizedColors();
            Color.colorToHSV(c.toColor(), hsv);
            float hue = hsv[0];

            if (!ballPresent && dist < BALL_IN_CM) {      // a ball arrived
                ballPresent = true;
                yVotes = 0; rVotes = 0; bVotes = 0;
            }

            if (ballPresent) {
                if (dist < BALL_IN_CM) {
                    // vote on color while ball is in front of sensor
                    if (hue < 50 || hue > 320)          rVotes++;
                    else if (hue >= 60 && hue <= 140)   yVotes++;
                    else if (hue >= 190 && hue <= 260)  bVotes++;
                    goneTimer.reset();
                } else if (dist > BALL_OUT_CM && goneTimer.milliseconds() > GONE_MS) {
                    // ball has passed -> count it
                    ballPresent = false;
                    if (total < MAX_BALLS) {
                        total++;
                        if (yVotes >= rVotes && yVotes >= bVotes) yellow++;
                        else if (rVotes >= bVotes)                red++;
                        else                                      blue++;
                    }
                }
            }

            if (gamepad1.x) {                              // reset
                total = 0; yellow = 0; red = 0; blue = 0;
                ballPresent = false;
            }

            telemetry.addData("TOTAL", "%d / %d %s", total, MAX_BALLS,
                    total >= MAX_BALLS ? " FULL" : "");
            telemetry.addData("Yellow", yellow);
            telemetry.addData("Red", red);
            telemetry.addData("Blue", blue);
            telemetry.addLine();
            telemetry.addData("Live dist (cm)", "%.2f", dist);
            telemetry.addData("Live hue", "%.1f", hue);
            telemetry.update();
        }
    }
}