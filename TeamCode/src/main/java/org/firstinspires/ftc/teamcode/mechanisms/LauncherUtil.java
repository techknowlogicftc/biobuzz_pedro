package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.opmodes.RobotConstants;

/**
 * Two-motor launcher with encoder-based velocity control.
 * Based on LaunchTestTeleOp from Ftc-Biobuzz.
 *
 * Hardware config names: "launchpollen", "launchnectar"
 * Speeds are in encoder ticks per second. Speed values live in RobotConstants.
 */
public class LauncherUtil {

    private DcMotorEx launchpollen;
    private DcMotorEx launchnectar;

    private int pollenTargetSpeed = RobotConstants.LAUNCHER_STOP_SPEED;
    private int nectarTargetSpeed = RobotConstants.LAUNCHER_STOP_SPEED;

    public void init(HardwareMap hwMap) {
        launchpollen = hwMap.get(DcMotorEx.class, "launchpollen");
        launchnectar = hwMap.get(DcMotorEx.class, "launchnectar");

        // Scale the feedforward by battery voltage so the same set speed gives the same power on a low battery
        double voltage = readBatteryVoltage(hwMap);
        double voltageScale = RobotConstants.LAUNCHER_NOMINAL_VOLTAGE / voltage;
        PIDFCoefficients pollenPidf = new PIDFCoefficients(
                RobotConstants.LAUNCHER_P, RobotConstants.LAUNCHER_I, RobotConstants.LAUNCHER_D,
                RobotConstants.LAUNCHER_F * voltageScale);
        PIDFCoefficients nectarPidf = new PIDFCoefficients(
                RobotConstants.NECTAR_LAUNCHER_P, RobotConstants.NECTAR_LAUNCHER_I, RobotConstants.NECTAR_LAUNCHER_D,
                RobotConstants.NECTAR_LAUNCHER_F * voltageScale);

        configureMotor(launchpollen, pollenPidf);
        configureMotor(launchnectar, nectarPidf);

        stop();
    }

    /**
     * Encoder-based velocity control with the given PIDF
     */
    private static void configureMotor(DcMotorEx motor, PIDFCoefficients pidf) {
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.getMotorType().setTicksPerRev(RobotConstants.LAUNCHER_TICKS_PER_REV);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    /**
     * Lowest voltage reported by the hubs (12V if none reports), used for feedforward compensation
     */
    public static double readBatteryVoltage(HardwareMap hwMap) {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hwMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0) {
                lowest = Math.min(lowest, v);
            }
        }
        return Double.isInfinite(lowest) ? RobotConstants.LAUNCHER_NOMINAL_VOLTAGE : lowest;
    }

    /**
     * True if velocity is within RobotConstants.LAUNCHER_VELOCITY_TOLERANCE_LOWER below / _UPPER above target
     */
    public static boolean isAtSpeed(int targetSpeed, double velocity) {
        return isAtSpeed(targetSpeed, velocity,
                RobotConstants.LAUNCHER_VELOCITY_TOLERANCE_LOWER, RobotConstants.LAUNCHER_VELOCITY_TOLERANCE_UPPER);
    }

    /**
     * Nectar launcher: true if velocity is within RobotConstants.NECTAR_VELOCITY_TOLERANCE_LOWER below / _UPPER above target
     */
    public static boolean isNectarAtSpeed(int targetSpeed, double velocity) {
        return isAtSpeed(targetSpeed, velocity,
                RobotConstants.NECTAR_VELOCITY_TOLERANCE_LOWER, RobotConstants.NECTAR_VELOCITY_TOLERANCE_UPPER);
    }

    private static boolean isAtSpeed(int targetSpeed, double velocity, double lower, double upper) {
        return velocity >= targetSpeed * (1.0 - lower) && velocity <= targetSpeed * (1.0 + upper);
    }

    public boolean isPollenAtSpeed() {
        return isPollenOn() && isAtSpeed(pollenTargetSpeed, getPollenVelocity());
    }

    public boolean isNectarAtSpeed() {
        return isNectarOn() && isNectarAtSpeed(nectarTargetSpeed, getNectarVelocity());
    }

    // ---------------- Both motors ----------------

    /**
     * Run both launcher motors at the given velocity (ticks/sec)
     */
    public void setSpeed(int speed) {
        setPollenSpeed(speed);
        setNectarSpeed(speed);
    }

    /**
     * Turn the launcher on at RobotConstants.NEAR_LAUNCH_SPEED, or off if either motor is running
     */
    public void toggle() {
        if (isOn()) {
            stop();
        } else {
            setSpeed(RobotConstants.NEAR_LAUNCH_SPEED);
        }
    }

    /**
     * Set speed proportionally from 0..1 (e.g. a trigger value) up to RobotConstants.LAUNCHER_MAX_SPEED
     */
    public void setSpeedFraction(double fraction) {
        setSpeed(fractionToSpeed(fraction));
    }

    /**
     * Stop both launcher motors
     */
    public void stop() {
        setSpeed(RobotConstants.LAUNCHER_STOP_SPEED);
    }

    /**
     * True if either motor has been told to run
     */
    public boolean isOn() {
        return isPollenOn() || isNectarOn();
    }

    // ---------------- Pollen motor ----------------

    /**
     * Run only the pollen launcher motor at the given velocity (ticks/sec)
     */
    public void setPollenSpeed(int speed) {
        pollenTargetSpeed = speed;
        launchpollen.setVelocity(speed);
    }

    /**
     * Set pollen speed proportionally from 0..1 up to RobotConstants.LAUNCHER_MAX_SPEED
     */
    public void setPollenSpeedFraction(double fraction) {
        setPollenSpeed(fractionToSpeed(fraction));
    }

    /**
     * Turn the pollen motor on at RobotConstants.NEAR_LAUNCH_SPEED, or off if it is already on
     */
    public void togglePollen() {
        setPollenSpeed(isPollenOn() ? RobotConstants.LAUNCHER_STOP_SPEED : RobotConstants.NEAR_LAUNCH_SPEED);
    }

    public void stopPollen() {
        setPollenSpeed(RobotConstants.LAUNCHER_STOP_SPEED);
    }

    public boolean isPollenOn() {
        return pollenTargetSpeed != RobotConstants.LAUNCHER_STOP_SPEED;
    }

    public int getPollenTargetSpeed() {
        return pollenTargetSpeed;
    }

    /**
     * Current pollen motor velocity in ticks/sec
     */
    public double getPollenVelocity() {
        return launchpollen.getVelocity();
    }

    /**
     * Current pollen motor speed in RPM (0 when the pollen motor is off)
     */
    public double getPollenRpm() {
        return isPollenOn() ? toRpm(launchpollen) : 0.0;
    }

    // ---------------- Nectar motor ----------------

    /**
     * Run only the nectar launcher motor at the given velocity (ticks/sec)
     */
    public void setNectarSpeed(int speed) {
        nectarTargetSpeed = speed;
        launchnectar.setVelocity(speed);
    }

    /**
     * Set nectar speed proportionally from 0..1 up to RobotConstants.LAUNCHER_MAX_SPEED
     */
    public void setNectarSpeedFraction(double fraction) {
        setNectarSpeed(fractionToSpeed(fraction));
    }

    /**
     * Turn the nectar motor on at RobotConstants.NEAR_LAUNCH_SPEED, or off if it is already on
     */
    public void toggleNectar() {
        setNectarSpeed(isNectarOn() ? RobotConstants.LAUNCHER_STOP_SPEED : RobotConstants.NEAR_LAUNCH_SPEED);
    }

    public void stopNectar() {
        setNectarSpeed(RobotConstants.LAUNCHER_STOP_SPEED);
    }

    public boolean isNectarOn() {
        return nectarTargetSpeed != RobotConstants.LAUNCHER_STOP_SPEED;
    }

    public int getNectarTargetSpeed() {
        return nectarTargetSpeed;
    }

    /**
     * Current nectar motor velocity in ticks/sec
     */
    public double getNectarVelocity() {
        return launchnectar.getVelocity();
    }

    /**
     * Current nectar motor speed in RPM (0 when the nectar motor is off)
     */
    public double getNectarRpm() {
        return isNectarOn() ? toRpm(launchnectar) : 0.0;
    }

    // ---------------- Helpers ----------------

    private static int fractionToSpeed(double fraction) {
        return (int) (fraction * RobotConstants.LAUNCHER_MAX_SPEED);
    }

    private static double toRpm(DcMotorEx motor) {
        double ticksPerRev = motor.getMotorType().getTicksPerRev();
        return (motor.getVelocity() / ticksPerRev) * 60.0;
    }
}
