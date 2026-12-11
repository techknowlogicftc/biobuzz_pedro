package org.firstinspires.ftc.teamcode.opmodes.teleop;

import android.graphics.Color;

import com.qualcomm.hardware.broadcom.BroadcomColorSensor;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.mechanisms.IntakeUtil;
import org.firstinspires.ftc.teamcode.opmodes.RobotConstants;

@TeleOp(name = "Ball Counter", group = "Sensor")
public class BallCounterTestTeleOp extends LinearOpMode {

    // ---- Tune these ----
    static final double BALL_IN_CM  = 10.0;   // closer than this = ball present
    static final double BALL_OUT_CM = 4.0;   // farther than this = ball gone
    static final double GONE_MS     = 150;   // must stay "gone" this long (holes in ball)
    static final int    MAX_BALLS   = 4;
    static final float  GAIN        = 4.5f;
    static final int    INTAKE_STEP = 25;    // intake ticks/sec per bumper press
    static final int    BLUE_EJECT_VOTES = 1;  // blue readings on one ball before ejecting (1 = first reading, more = fewer false ejects)
    static final double EJECT_MS    = 1000;   // run the intake outward this long to push a blue ball back out
    static final double EJECT_PAUSE_MS = 100; // intake stopped this long before the outtake starts

    private final IntakeUtil intake = new IntakeUtil();
    private int intakeSpeed = RobotConstants.INTAKE_SPEED;  // speed used when the intake is on (ticks/sec)

    private boolean ejecting = false;          // ejecting a blue ball (pause, then outtake)
    private boolean outtakeStarted = false;    // eject pause is over and the intake is running outward
    private final ElapsedTime ejectTimer = new ElapsedTime();
    private int blueEjected = 0;
    private boolean ejectCancelled = false;    // A cancelled the eject: don't eject this same ball again

    @Override
    public void runOpMode() {
        // REV Color Sensor V3 (Broadcom APDS-9151). The SDK has no setIntegrationTime / setMeasurementRate:
        // timing is set through the sensor Parameters and applied with initialize().
        RevColorSensorV3 colorSensor = hardwareMap.get(RevColorSensorV3.class, "color");
        BroadcomColorSensor.Parameters params = colorSensor.getParameters().clone();
        // Color: integration time = light sensor resolution (16 bit = 25 ms); new color every 25 ms (default 100 ms).
        // The measurement rate must not be shorter than the integration time.
        BroadcomColorSensor.Parameters.lightSensorResolution = BroadcomColorSensor.LSResolution.R16BIT;  // static field
        params.lightSensorMeasRate = BroadcomColorSensor.LSMeasurementRate.R25ms;
        // Distance (proximity) - what detects a ball: new reading every 12.5 ms (default 100 ms)
        params.proximityMeasRate = BroadcomColorSensor.PSMeasurementRate.R12_5ms;
        // Hardware gain for the shorter integration time (default GAIN_3); lower it if colors saturate up close
        params.gain = BroadcomColorSensor.Gain.GAIN_3;
        colorSensor.initialize(params);

        colorSensor.setGain(GAIN);  // software scaling for getNormalizedColors(), separate from the hardware gain
        intake.init(hardwareMap);

        int total = 0, yellow = 0, red = 0, blue = 0;
        boolean ballPresent = false;
        int yVotes = 0, rVotes = 0, bVotes = 0;
        ElapsedTime goneTimer = new ElapsedTime();
        float[] hsv = new float[3];

        telemetry.addLine("Ready. A = intake on/off, RB/LB = intake faster/slower, X = reset count.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            handleIntakeControl();

            double dist = colorSensor.getDistance(DistanceUnit.CM);
            NormalizedRGBA c = colorSensor.getNormalizedColors();
            Color.colorToHSV(c.toColor(), hsv);
            float hue = hsv[0];

            if (!ballPresent && dist < BALL_IN_CM) {      // a ball arrived
                ballPresent = true;
                yVotes = 0; rVotes = 0; bVotes = 0;
                ejectCancelled = false;
            }

            if (ballPresent) {
                if (dist < BALL_IN_CM) {
                    // vote on color while ball is in front of sensor
                    if (hue < 50 || hue > 320)          rVotes++;
                    else if (hue >= 60 && hue <= 140)   yVotes++;
                    else if (hue >= 190 && hue <= 260)  bVotes++;
                    goneTimer.reset();

                    // Blue ball: push it straight back out instead of letting it in
                    if (!ejecting && !ejectCancelled && bVotes >= BLUE_EJECT_VOTES) {
                        startEject();
                    }
                } else if (ejecting) {
                    // Ejected ball leaving the sensor is not counted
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

            // Eject done: forget the ejected ball and leave the intake off (A to start again)
            // Eject pause over: start pushing the ball back out
            if (ejecting && !outtakeStarted && ejectTimer.milliseconds() >= EJECT_PAUSE_MS) {
                intake.outtake();
                outtakeStarted = true;
            }
            if (ejecting && ejectTimer.milliseconds() >= EJECT_PAUSE_MS + EJECT_MS) {
                finishEject();
                ballPresent = false;
            }

            if (gamepad1.x) {                              // reset
                total = 0; yellow = 0; red = 0; blue = 0; blueEjected = 0;
                ballPresent = false;
            }

            telemetry.addData("Intake", ejecting ? "EJECTING BLUE" : intake.isOn() ? "ON (A to stop)" : "OFF (A to start)");
            telemetry.addData("Intake speed", "%d ticks/s (RB +%d / LB -%d)", intakeSpeed, INTAKE_STEP, INTAKE_STEP);
            telemetry.addData("Intake actual", "%.0f ticks/s", intake.getVelocity());
            telemetry.addData("TOTAL", "%d / %d %s", total, MAX_BALLS,
                    total >= MAX_BALLS ? " FULL" : "");
            telemetry.addData("Yellow", yellow);
            telemetry.addData("Red", red);
            telemetry.addData("Blue", blue);
            telemetry.addData("Blue ejected", blueEjected);
            telemetry.addLine();
            telemetry.addData("Live dist (cm)", "%.2f", dist);
            telemetry.addData("Live hue", "%.1f", hue);
            telemetry.update();
        }

        intake.stop();
    }

    /**
     * Gamepad1 A starts the intake at intakeSpeed or stops it if it is running.
     * Right / left bumper raise / lower intakeSpeed by INTAKE_STEP (between INTAKE_STEP and
     * RobotConstants.INTAKE_ADJUST_MAX_SPEED); a running intake changes speed right away.
     */
    private void handleIntakeControl() {
        // Read every edge each loop so a stale press is never picked up later
        boolean aPressed = gamepad1.aWasPressed();
        boolean rbPressed = gamepad1.rightBumperWasPressed();
        boolean lbPressed = gamepad1.leftBumperWasPressed();

        if (rbPressed || lbPressed) {
            int change = (rbPressed ? INTAKE_STEP : 0) - (lbPressed ? INTAKE_STEP : 0);
            intakeSpeed = Math.max(INTAKE_STEP,
                    Math.min(RobotConstants.INTAKE_ADJUST_MAX_SPEED, intakeSpeed + change));
            if (intake.isOn() && !ejecting) {
                intake.setSpeed(intakeSpeed);
            }
        }

        if (aPressed) {
            if (ejecting) {
                // A during an eject cancels it and leaves the intake off
                ejecting = false;
                ejectCancelled = true;
                intake.stop();
            } else if (intake.isOn()) {
                intake.stop();
            } else {
                intake.setSpeed(intakeSpeed);
            }
        }
    }

    /**
     * Blue ball at the sensor: stop the intake now; the loop starts the outtake after EJECT_PAUSE_MS
     * and runs it for EJECT_MS
     */
    private void startEject() {
        ejecting = true;
        outtakeStarted = false;
        intake.stop();
        ejectTimer.reset();
        blueEjected++;
    }

    /**
     * End the eject: stop the intake and leave it off - the driver restarts it with A
     */
    private void finishEject() {
        ejecting = false;
        intake.stop();
    }
}
