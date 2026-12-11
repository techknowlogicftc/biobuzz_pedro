package org.firstinspires.ftc.teamcode.mechanisms;

import android.graphics.Color;

import com.qualcomm.hardware.broadcom.BroadcomColorSensor;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.opmodes.RobotConstants;

/**
 * Counts balls taken in by the intake with the color sensor, and ejects the opponent's color.
 * Same detection logic as BallCounterTestTeleOp.
 *
 * Hardware config name: "color" (REV Color Sensor V3)
 *
 * Call update() once per loop. While the intake is pulling in (target speed > 0):
 * - a ball counts when it has passed the sensor; when the count reaches RobotConstants.BALL_MAX_COUNT the
 *   intake is stopped (once - the driver can start it again)
 * - an opponent ball (red for the Blue alliance, blue for the Red alliance) is ejected: intake stopped for
 *   RobotConstants.BALL_EJECT_PAUSE_MS, run outward for RobotConstants.BALL_EJECT_MS, then left off.
 *   Ejected balls are not counted.
 * Yellow balls are never ejected.
 */
public class BallCounterUtil {

    public enum BallColor { NONE, YELLOW, RED, BLUE }

    private RevColorSensorV3 colorSensor;
    private IntakeUtil intake;
    private BallColor ejectColor;              // opponent color to push back out

    private boolean enabled = true;            // false while shooting: balls passing the sensor are not counted

    // Counts
    private int total = 0, yellow = 0, red = 0, blue = 0, ejected = 0;

    // Current ball
    private boolean ballPresent = false;
    private int yVotes = 0, rVotes = 0, bVotes = 0;
    private final ElapsedTime goneTimer = new ElapsedTime();

    // Eject
    private boolean ejecting = false;          // pause, then outtake
    private boolean outtakeStarted = false;    // pause over, intake running outward
    private boolean ejectCancelled = false;    // driver took over: don't eject this same ball again
    private final ElapsedTime ejectTimer = new ElapsedTime();

    // Last readings (telemetry)
    private double distanceCm = 0;
    private float hue = 0;
    private float saturation = 0;
    private final float[] hsv = new float[3];

    /**
     * @param intake         the intake this counter stops / reverses
     * @param isBlueAlliance true ejects red balls, false ejects blue balls
     */
    public void init(HardwareMap hwMap, IntakeUtil intake, boolean isBlueAlliance) {
        this.intake = intake;
        this.ejectColor = isBlueAlliance ? BallColor.RED : BallColor.BLUE;

        // REV Color Sensor V3 (Broadcom APDS-9151): timing is set through Parameters and applied with initialize()
        colorSensor = hwMap.get(RevColorSensorV3.class, "color");
        BroadcomColorSensor.Parameters params = colorSensor.getParameters().clone();
        // Color: integration time = light sensor resolution (16 bit = 25 ms); new color every 25 ms (default 100 ms)
        BroadcomColorSensor.Parameters.lightSensorResolution = BroadcomColorSensor.LSResolution.R16BIT;  // static field
        params.lightSensorMeasRate = BroadcomColorSensor.LSMeasurementRate.R25ms;
        // Distance (proximity) - what detects a ball: new reading every 12.5 ms (default 100 ms)
        params.proximityMeasRate = BroadcomColorSensor.PSMeasurementRate.R12_5ms;
        params.gain = BroadcomColorSensor.Gain.GAIN_3;
        colorSensor.initialize(params);

        colorSensor.setGain(RobotConstants.BALL_SENSOR_GAIN);  // software scaling for getNormalizedColors()
    }

    /**
     * Read the sensor, count balls, run the eject and stop the intake when full. Call once per loop.
     */
    public void update() {
        distanceCm = colorSensor.getDistance(DistanceUnit.CM);
        NormalizedRGBA c = colorSensor.getNormalizedColors();
        Color.colorToHSV(c.toColor(), hsv);
        hue = hsv[0];
        saturation = hsv[1];

        if (!enabled) {
            ballPresent = false;
            return;
        }

        boolean intaking = intake.getTargetSpeed() > 0;

        if (!ballPresent && distanceCm < RobotConstants.BALL_IN_CM) {      // a ball arrived
            ballPresent = true;
            yVotes = 0; rVotes = 0; bVotes = 0;
            ejectCancelled = false;
        }

        if (ballPresent) {
            if (distanceCm < RobotConstants.BALL_IN_CM) {
                // vote on color while the ball is in front of the sensor. Low-saturation readings (gray / white /
                // dark: ball holes, edges, the robot frame) give no vote - the ball still counts, it just can't
                // trigger an eject from them
                BallColor seen = colorFromHsv(hue, saturation);
                if (seen == BallColor.RED)         rVotes++;
                else if (seen == BallColor.YELLOW) yVotes++;
                else if (seen == BallColor.BLUE)   bVotes++;
                goneTimer.reset();

                // Opponent ball: push it straight back out instead of letting it in
                if (intaking && !ejecting && !ejectCancelled
                        && votesFor(ejectColor) >= RobotConstants.BALL_EJECT_VOTES) {
                    startEject();
                }
            } else if (ejecting) {
                // Ejected ball leaving the sensor is not counted
            } else if (distanceCm > RobotConstants.BALL_OUT_CM && goneTimer.milliseconds() > RobotConstants.BALL_GONE_MS) {
                // ball has passed -> count it (only when it went in)
                ballPresent = false;
                if (intaking && total < RobotConstants.BALL_MAX_COUNT) {
                    total++;
                    if (yVotes >= rVotes && yVotes >= bVotes) yellow++;
                    else if (rVotes >= bVotes)                red++;
                    else                                      blue++;

                    if (total >= RobotConstants.BALL_MAX_COUNT) {
                        intake.stop();   // full
                    }
                }
            }
        }

        // Eject pause over: start pushing the ball back out
        if (ejecting && !outtakeStarted && ejectTimer.milliseconds() >= RobotConstants.BALL_EJECT_PAUSE_MS) {
            intake.outtake();
            outtakeStarted = true;
        }
        // Eject done: forget the ejected ball and leave the intake off
        if (ejecting && ejectTimer.milliseconds() >= RobotConstants.BALL_EJECT_PAUSE_MS + RobotConstants.BALL_EJECT_MS) {
            ejecting = false;
            intake.stop();
            ballPresent = false;
        }
    }

    /**
     * Opponent ball at the sensor: stop the intake now; update() starts the outtake after the pause
     */
    private void startEject() {
        ejecting = true;
        outtakeStarted = false;
        intake.stop();
        ejectTimer.reset();
        ejected++;
    }

    /**
     * Driver took over the intake: end an eject without touching the intake, and don't eject this ball again
     */
    public void cancelEject() {
        if (ejecting) {
            ejecting = false;
            ejectCancelled = true;
        }
    }

    /**
     * Counting on/off. Turn off while shooting so balls fed to the launcher are not counted or ejected;
     * turning it off also cancels an eject in progress.
     */
    public void setEnabled(boolean enabled) {
        if (!enabled && ejecting) {
            ejecting = false;
            intake.stop();
        }
        this.enabled = enabled;
    }

    public void resetCount() {
        total = 0; yellow = 0; red = 0; blue = 0; ejected = 0;
        ballPresent = false;
    }

    /**
     * One ball left the robot (e.g. a nectar shot): take 1 off the total, never below 0.
     * The per-color counts are left as they are, since which ball left is not known.
     */
    public void decrementCount() {
        if (total > 0) {
            total--;
        }
    }

    private int votesFor(BallColor color) {
        switch (color) {
            case RED:    return rVotes;
            case BLUE:   return bVotes;
            case YELLOW: return yVotes;
            default:     return 0;
        }
    }

    /**
     * Ball color from hue, or NONE when the reading has too little color (saturation below
     * RobotConstants.BALL_MIN_SATURATION) - gray reads as hue 0, which would otherwise look red
     */
    private static BallColor colorFromHsv(float hue, float saturation) {
        if (saturation < RobotConstants.BALL_MIN_SATURATION) return BallColor.NONE;
        if (hue < 50 || hue > 320)          return BallColor.RED;
        else if (hue >= 60 && hue <= 140)   return BallColor.YELLOW;
        else if (hue >= 190 && hue <= 260)  return BallColor.BLUE;
        return BallColor.NONE;
    }

    // ---------------- Getters ----------------

    public int getTotal()        { return total; }
    public int getYellow()       { return yellow; }
    public int getRed()          { return red; }
    public int getBlue()         { return blue; }
    public int getEjected()      { return ejected; }
    public boolean isFull()      { return total >= RobotConstants.BALL_MAX_COUNT; }
    public boolean isEjecting()  { return ejecting; }
    public BallColor getEjectColor() { return ejectColor; }
    public double getDistanceCm() { return distanceCm; }
    public float getHue()        { return hue; }
    public float getSaturation() { return saturation; }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Balls", "%d / %d%s  (Y %d  R %d  B %d)", total, RobotConstants.BALL_MAX_COUNT,
                isFull() ? " FULL" : "", yellow, red, blue);
        telemetry.addData("Ball Eject", "%s  %s ejected: %d", ejecting ? "EJECTING" : (enabled ? "watching" : "off (shooting)"),
                ejectColor, ejected);
        telemetry.addData("Ball Sensor", "%.1f cm  hue %.0f  sat %.2f%s", distanceCm, hue, saturation,
                saturation < RobotConstants.BALL_MIN_SATURATION ? " (ignored)" : "");
    }
}
