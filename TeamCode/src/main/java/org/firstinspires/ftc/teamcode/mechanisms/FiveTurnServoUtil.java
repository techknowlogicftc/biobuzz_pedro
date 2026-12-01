package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.opmodes.RobotConstants;

/**
 * goBILDA 5-turn (1800 degree) servo with open/close positions.
 *
 * Hardware config name: "stinger"
 * The PWM range is widened to 500-2500us to use the servo's full 5-turn travel.
 * Positions are 0..1 and live in RobotConstants (0.5 = middle of travel).
 */
public class FiveTurnServoUtil {

    private static final double FULL_RANGE_DEG = 1800.0;   // 5 turns

    private ServoImplEx servo;
    private boolean open = false;

    public void init(HardwareMap hwMap) {
        servo = hwMap.get(ServoImplEx.class, "stinger");
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500)); // match goBILDA's full range

        close();
    }

    public void open() {
        servo.setPosition(RobotConstants.FIVE_TURN_SERVO_OPEN_POSITION);
        open = true;
    }

    public void close() {
        servo.setPosition(RobotConstants.FIVE_TURN_SERVO_CLOSED_POSITION);
        open = false;
    }

    /**
     * Open if closed, close if open
     */
    public void toggle() {
        if (open) {
            close();
        } else {
            open();
        }
    }

    /**
     * Move to the middle of travel (2.5 turns)
     */
    public void home() {
        servo.setPosition(RobotConstants.FIVE_TURN_SERVO_HOME_POSITION);
        open = false;
    }

    /**
     * Move to an angle in degrees from the middle of travel (-900..900)
     */
    public void setDegreesFromCenter(double degrees) {
        servo.setPosition(RobotConstants.FIVE_TURN_SERVO_HOME_POSITION + degrees / FULL_RANGE_DEG);
    }

    public boolean isOpen() {
        return open;
    }

    /**
     * Last commanded position (servos do not report their actual position)
     */
    public double getPosition() {
        return servo.getPosition();
    }
}
