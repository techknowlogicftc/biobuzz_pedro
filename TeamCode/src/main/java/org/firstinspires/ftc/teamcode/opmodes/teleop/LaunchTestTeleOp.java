package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.IntakeUtil;
import org.firstinspires.ftc.teamcode.mechanisms.LauncherUtil;
import org.firstinspires.ftc.teamcode.mechanisms.ServoUtil;
import org.firstinspires.ftc.teamcode.opmodes.RobotConstants;

/**
 * LaunchTestTeleOp - launcher velocity PIDF tuner.
 *
 * Tunes one launcher motor at a time (pollen or nectar) and applies every change live, so you can copy
 * the final numbers into RobotConstants (LAUNCHER_P / _I / _D / _F, GATE_DELAY_MS).
 *
 * TUNING STEPS
 * 1. Measure F: full battery, hold A. The motor runs at full power; telemetry shows the top speed and the
 *    F it gives (32767 / top speed, normalized to 12V). Releasing A copies that F into the F value.
 * 2. Tune P: press Y to run at the target speed, then X to feed balls (gate feeds only while at speed,
 *    same as teleop). Each shot shows its speed dip and recovery time. Raise P until recovery is quick
 *    without oscillating (speed bouncing above/below target), then back off a little.
 * 3. Add I only if the speed settles a little below the target.
 * 4. Gate delay: "Spin-up" is the time from Y to first at-speed. Once speed holds well, set GATE_DELAY_MS
 *    to about 200-300.
 *
 * CONTROLS (gamepad1)
 * - A (hold):         full power, measure top speed / F
 * - Y:                run at target speed on / off
 * - X:                feed on / off (closes the gate only while at speed; pollen also runs the intake)
 * - B:                switch motor pollen <-> nectar (stops everything)
 * - Dpad up / down:   select value (P, I, D, F, Target)
 * - Dpad right / left: increase / decrease selected value
 * - Right / left bumper: step size x10 / /10
 * - Back:             clear shot history
 */
@TeleOp(name = "Launch Test (PIDF Tuner)", group = "Test")
public class LaunchTestTeleOp extends OpMode {

    private static final String[] NAMES = {"P", "I", "D", "F", "Target"};
    private static final int P = 0, I = 1, D = 2, F = 3, TARGET = 4;
    private static final int SHOT_HISTORY = 5;

    private DcMotorEx pollenMotor;
    private DcMotorEx nectarMotor;
    private ServoUtil servos;
    private IntakeUtil intake;

    private boolean tuningPollen = true;
    private final double[] values = new double[5];
    private final double[] steps = {1.0, 0.1, 0.1, 0.1, 25};
    private int selected = P;

    private boolean running = false;      // Y: velocity control at the target
    private boolean feeding = false;      // X: speed-gated feeding
    private boolean measuring = false;    // A held: full power

    // F measurement
    private double maxVelocity = 0;
    private double voltageAtMax = RobotConstants.LAUNCHER_NOMINAL_VOLTAGE;
    private double measuredF = 0;

    // Spin-up and shot recovery
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private double spinUpMs = -1;
    private boolean inShot = false;
    private double shotMinVelocity = 0;
    private double shotMaxAfter = 0;
    private final ElapsedTime shotTimer = new ElapsedTime();
    private final String[] shots = new String[SHOT_HISTORY];
    private int shotCount = 0;

    @Override
    public void init() {
        pollenMotor = hardwareMap.get(DcMotorEx.class, "launchpollen");
        nectarMotor = hardwareMap.get(DcMotorEx.class, "launchnectar");
        for (DcMotorEx motor : new DcMotorEx[]{pollenMotor, nectarMotor}) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.getMotorType().setTicksPerRev(RobotConstants.LAUNCHER_TICKS_PER_REV);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setVelocity(0);
        }

        servos = new ServoUtil();
        servos.init(hardwareMap);   // gates start open (holding)
        intake = new IntakeUtil();
        intake.init(hardwareMap);

        values[P] = RobotConstants.LAUNCHER_P;
        values[I] = RobotConstants.LAUNCHER_I;
        values[D] = RobotConstants.LAUNCHER_D;
        values[F] = RobotConstants.LAUNCHER_F;
        resetTarget();
        applyPidf();

        telemetry.addData("Status", "Launch PIDF tuner ready - hold A to measure F, Y to run");
        telemetry.update();
    }

    @Override
    public void loop() {
        handleButtons();

        DcMotorEx motor = motor();
        double velocity = motor.getVelocity();

        if (measuring) {
            double voltage = LauncherUtil.readBatteryVoltage(hardwareMap);
            if (velocity > maxVelocity) {
                maxVelocity = velocity;
                voltageAtMax = voltage;
            }
            measuredF = maxVelocity > 0
                    ? 32767.0 / (maxVelocity * RobotConstants.LAUNCHER_NOMINAL_VOLTAGE / voltageAtMax) : 0;
        }

        boolean atSpeed = running && LauncherUtil.isAtSpeed(target(), velocity);
        if (running) {
            trackSpinUpAndShots(velocity, atSpeed);
        }
        if (feeding) {
            if (atSpeed) {
                closeGate();
            } else {
                openGate();
            }
        }

        updateTelemetry(velocity, atSpeed);
    }

    private void handleButtons() {
        // Read every edge each loop so a stale press is never picked up later
        boolean a = gamepad1.a;
        boolean yPressed = gamepad1.yWasPressed();
        boolean xPressed = gamepad1.xWasPressed();
        boolean bPressed = gamepad1.bWasPressed();
        boolean upPressed = gamepad1.dpadUpWasPressed();
        boolean downPressed = gamepad1.dpadDownWasPressed();
        boolean rightPressed = gamepad1.dpadRightWasPressed();
        boolean leftPressed = gamepad1.dpadLeftWasPressed();
        boolean rbPressed = gamepad1.rightBumperWasPressed();
        boolean lbPressed = gamepad1.leftBumperWasPressed();
        boolean backPressed = gamepad1.backWasPressed();

        // A held: full power to measure top speed
        if (a && !measuring) {
            stopAll();
            measuring = true;
            maxVelocity = 0;
            motor().setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor().setPower(1.0);
        } else if (!a && measuring) {
            measuring = false;
            motor().setPower(0);
            motor().setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            if (measuredF > 0) {
                values[F] = round(measuredF, 2);
            }
            applyPidf();
        }
        if (measuring) {
            return;  // ignore other buttons while measuring
        }

        if (bPressed) {
            stopAll();
            tuningPollen = !tuningPollen;
            resetTarget();
            clearShots();
            applyPidf();
        }

        if (yPressed) {
            if (running) {
                stopAll();
            } else {
                running = true;
                spinUpMs = -1;
                inShot = false;
                spinUpTimer.reset();
                applyPidf();  // re-read the battery voltage for the feedforward
                motor().setVelocity(target());
            }
        }

        if (xPressed && running) {
            feeding = !feeding;
            if (feeding) {
                if (tuningPollen) {
                    intake.intake();
                }
            } else {
                openGate();
                intake.stop();
            }
        }

        if (upPressed) {
            selected = (selected + NAMES.length - 1) % NAMES.length;
        }
        if (downPressed) {
            selected = (selected + 1) % NAMES.length;
        }
        if (rbPressed) {
            steps[selected] *= 10;
        }
        if (lbPressed) {
            steps[selected] /= 10;
        }
        if (rightPressed || leftPressed) {
            double delta = rightPressed ? steps[selected] : -steps[selected];
            values[selected] = Math.max(0, round(values[selected] + delta, 4));
            if (selected == TARGET) {
                values[TARGET] = Math.min(values[TARGET], RobotConstants.LAUNCHER_MAX_SPEED);
                if (running) {
                    motor().setVelocity(target());
                }
            } else {
                applyPidf();
            }
        }

        if (backPressed) {
            clearShots();
        }
    }

    /**
     * Spin-up time from Y to first at-speed, then each shot: lowest speed in the dip, time to get back in
     * tolerance, and the highest speed in the 300ms after recovering (overshoot)
     */
    private void trackSpinUpAndShots(double velocity, boolean atSpeed) {
        if (spinUpMs < 0) {
            if (atSpeed) {
                spinUpMs = spinUpTimer.milliseconds();
            }
            return;
        }

        if (!inShot && velocity < target() * (1.0 - RobotConstants.LAUNCHER_VELOCITY_TOLERANCE_LOWER)) {
            inShot = true;
            shotMinVelocity = velocity;
            shotTimer.reset();
        }
        if (inShot) {
            shotMinVelocity = Math.min(shotMinVelocity, velocity);
            if (atSpeed) {
                inShot = false;
                double recoveryMs = shotTimer.milliseconds();
                double dipPct = 100.0 * (target() - shotMinVelocity) / target();
                shotMaxAfter = velocity;
                shotTimer.reset();
                addShot(String.format("dip %.0f (-%.1f%%)  recover %.0f ms", shotMinVelocity, dipPct, recoveryMs));
            }
        } else if (shotTimer.milliseconds() < 300 && shotCount > 0) {
            shotMaxAfter = Math.max(shotMaxAfter, velocity);
        }
    }

    private void addShot(String line) {
        System.arraycopy(shots, 0, shots, 1, SHOT_HISTORY - 1);
        shots[0] = line;
        shotCount++;
    }

    private void clearShots() {
        for (int i = 0; i < SHOT_HISTORY; i++) {
            shots[i] = null;
        }
        shotCount = 0;
        shotMaxAfter = 0;
    }

    private void updateTelemetry(double velocity, boolean atSpeed) {
        double voltage = LauncherUtil.readBatteryVoltage(hardwareMap);
        telemetry.addData("Motor", tuningPollen ? "POLLEN (B to switch)" : "NECTAR (B to switch)");
        telemetry.addData("Battery", "%.2f V", voltage);

        if (measuring) {
            telemetry.addData("MEASURING F", "hold A until the speed stops rising");
            telemetry.addData("Velocity", "%.0f ticks/s", velocity);
            telemetry.addData("Top speed", "%.0f ticks/s at %.2f V", maxVelocity, voltageAtMax);
            telemetry.addData("F (12V)", "%.2f  (copied to F on release)", measuredF);
            telemetry.update();
            return;
        }

        telemetry.addData("State", "%s%s", running ? "RUNNING" : "STOPPED", feeding ? " + FEEDING" : "");
        telemetry.addData("Velocity", "%.0f / %d ticks/s  %s", velocity, target(),
                running ? (atSpeed ? "AT SPEED" : "RECOVERING") : "");
        telemetry.addData("Spin-up", spinUpMs < 0 ? "-" : String.format("%.0f ms", spinUpMs));
        if (measuredF > 0) {
            telemetry.addData("Measured top speed", "%.0f ticks/s -> F %.2f", maxVelocity, measuredF);
        }

        telemetry.addLine("--- Values (dpad up/down select, left/right change, bumpers step) ---");
        for (int i = 0; i < NAMES.length; i++) {
            String format = i == TARGET ? "%.0f" : "%.3f";
            telemetry.addData((i == selected ? ">> " : "   ") + NAMES[i],
                    String.format(format, values[i]) + "   step " + String.format(format, steps[i]));
        }

        telemetry.addLine("--- Shots (newest first, Back clears) ---");
        if (shotCount == 0) {
            telemetry.addLine("  none yet - Y to run, X to feed");
        }
        for (String shot : shots) {
            if (shot != null) {
                telemetry.addLine("  " + shot);
            }
        }
        if (shotCount > 0) {
            telemetry.addData("Peak after last recovery", "%.0f (+%.1f%%)  %s", shotMaxAfter,
                    100.0 * (shotMaxAfter - target()) / target(),
                    shotMaxAfter > target() * (1.0 + RobotConstants.LAUNCHER_VELOCITY_TOLERANCE_UPPER)
                            ? "OVERSHOOT - lower P" : "");
        }

        telemetry.addLine("--- Copy to RobotConstants ---");
        telemetry.addLine(String.format("LAUNCHER_P = %.3f; LAUNCHER_I = %.3f;", values[P], values[I]));
        telemetry.addLine(String.format("LAUNCHER_D = %.3f; LAUNCHER_F = %.3f;", values[D], values[F]));
        telemetry.addLine("A=measure F  Y=run  X=feed  B=motor  Back=clear");
        telemetry.update();
    }

    // ---------------- Helpers ----------------

    private DcMotorEx motor() {
        return tuningPollen ? pollenMotor : nectarMotor;
    }

    private int target() {
        return (int) values[TARGET];
    }

    private void resetTarget() {
        values[TARGET] = tuningPollen ? RobotConstants.CENTER_POLLEN_LAUNCH_SPEED : RobotConstants.CENTER_NECTAR_LAUNCH_SPEED;
    }

    /**
     * Apply the current P/I/D/F to the selected motor, with F scaled by 12V / battery voltage (same as LauncherUtil)
     */
    private void applyPidf() {
        double voltage = LauncherUtil.readBatteryVoltage(hardwareMap);
        double f = values[F] * RobotConstants.LAUNCHER_NOMINAL_VOLTAGE / voltage;
        motor().setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(values[P], values[I], values[D], f));
    }

    private void closeGate() {
        if (tuningPollen) {
            if (servos.isPollenOpen()) servos.closePollen();
        } else {
            if (servos.isNectarOpen()) servos.closeNectar();
        }
    }

    private void openGate() {
        if (tuningPollen) {
            if (!servos.isPollenOpen()) servos.openPollen();
        } else {
            if (!servos.isNectarOpen()) servos.openNectar();
        }
    }

    private void stopAll() {
        running = false;
        feeding = false;
        pollenMotor.setVelocity(0);
        nectarMotor.setVelocity(0);
        intake.stop();
        servos.openPollen();
        servos.openNectar();
    }

    private static double round(double value, int places) {
        double scale = Math.pow(10, places);
        return Math.round(value * scale) / scale;
    }

    @Override
    public void stop() {
        stopAll();
    }
}
