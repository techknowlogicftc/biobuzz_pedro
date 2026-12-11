package org.firstinspires.ftc.teamcode.opmodes.teleop;

/**
 * BaseLinearTeleOp - LinearOpMode TeleOp base class for two-player control (ported from Decode_Pedro to Pedro Pathing 3).
 *
 * Same architecture as Decode_Pedro:
 * - Alliance-agnostic design using AllianceConfig (thin Blue/Red subclasses)
 * - Starting pose comes from PoseHolder (set by autonomous), falling back to the alliance home pose
 * - Main loop calls one handler per subsystem, then displays telemetry
 *
 * Mechanisms use the shared utils in org.firstinspires.ftc.teamcode.mechanisms:
 * - LauncherUtil for the two launcher motors
 * - IntakeUtil for the intake motor
 * - ServoUtil for the pollen and nectar gate servos
 * - LimelightUtil for AprilTag detection of the alliance goal tag
 *
 * GAMEPAD1 CONTROLS (Driver):
 * - Left stick: Forward/backward and strafe movement
 * - Right stick: Robot rotation
 * - Right trigger: Slow mode (RobotConstants.SLOW_MODE_MULTIPLIER)
 * - Left + right bumper (hold): Drive to the shooting position if inside the shooting zone (release to cancel)
 * - Back (press to toggle): Turn to face the alliance goal AprilTag cluster using the Limelight.
 *   Stays on, holding the goal heading, until Back is pressed again, the right stick is moved,
 *   or the pollen launcher is turned off with X
 * - X button: Toggle pollen launcher (on at RobotConstants.NEAR_LAUNCH_SPEED, press again to stop);
 *   the pollen gate opens automatically once the launcher reaches speed, then feeds only while it is at speed
 *   (holds the next ball while the launcher recovers from a shot). Turning it off also ends goal align
 * - B button: Toggle nectar launcher (on at RobotConstants.NEAR_LAUNCH_SPEED, press again to stop);
 *   once the launcher reaches speed the nectar gate closes to feed one ball; when that shot drops the speed the
 *   gate opens and stays open until the nectar launcher is turned on again
 * - Right bumper: Add RobotConstants.LAUNCHER_SPEED_STEP to every running launcher
 * - Left bumper: Subtract RobotConstants.LAUNCHER_SPEED_STEP from every running launcher
 * - Dpad left: Toggle pollen gate servo (open, press again to close); takes over from speed-gated feeding
 * - Gamepad2 dpad left: Toggle nectar gate servo (open, press again to close)
 *
 * GAMEPAD2 CONTROLS (Operator):
 * - Y button: Toggle intake (press again to stop)
 * - A button: Toggle outtake (press again to stop)
 * - Right bumper: Add RobotConstants.INTAKE_SPEED_STEP to the intake/outtake if it is running
 * - Left bumper: Subtract RobotConstants.INTAKE_SPEED_STEP from the intake/outtake if it is running
 * - Dpad up (hold): Raise the lift at RobotConstants.LIFT_UP_SPEED
 * - Dpad down (hold): Lower the lift at RobotConstants.LIFT_DOWN_SPEED
 *
 * Subclasses must implement:
 * - getAllianceConfig(): Provide alliance-specific configuration (Blue/Red)
 */

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.BallCounterUtil;
import org.firstinspires.ftc.teamcode.mechanisms.FiveTurnServoUtil;
import org.firstinspires.ftc.teamcode.mechanisms.IntakeUtil;
import org.firstinspires.ftc.teamcode.mechanisms.LauncherUtil;
import org.firstinspires.ftc.teamcode.mechanisms.LiftUtil;
import org.firstinspires.ftc.teamcode.mechanisms.LimelightUtil;
import org.firstinspires.ftc.teamcode.mechanisms.ServoUtil;
import org.firstinspires.ftc.teamcode.opmodes.AllianceConfig;
import org.firstinspires.ftc.teamcode.opmodes.PoseHolder;
import org.firstinspires.ftc.teamcode.opmodes.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class BaseLinearTeleOp extends LinearOpMode {
    // Hardware components
    protected Follower follower;                    // Main robot movement controller
    protected LauncherUtil launcher;                // Two-motor launcher
    protected IntakeUtil intake;                    // Intake motor
    protected BallCounterUtil ballCounter;          // Counts intake balls, ejects the opponent's color, stops when full
    protected boolean pollenWasOn = false;          // Pollen launcher state last loop: reset the ball count when it turns off
    protected boolean nectarWasOn = false;          // Nectar launcher state last loop: one ball fewer when it turns off
    protected LiftUtil lift;                        // Lift motor
    protected FiveTurnServoUtil stinger;            // Stinger (goBILDA 5-turn servo)
    protected ServoUtil servos;                     // Pollen and nectar gate servos
    protected LimelightUtil limelight;              // Limelight3A AprilTag camera

    // Alliance-specific configuration
    protected AllianceConfig allianceConfig;

    // Control states
    protected boolean slowMode = false;             // Tracks whether slow mode is held
    protected DrivePowers lastDrivePowers = DrivePowers.zero();  // Last powers sent to the follower (for telemetry)
    protected boolean aligning = false;             // Tracks whether goal alignment is active (toggled by gamepad1 back)
    protected boolean aligned = false;              // Tracks whether the robot is facing the goal tag
    protected Double alignTargetHeading = null;     // Goal align: heading (radians) the Limelight says faces the goal; null until first seen
    protected int speedSteps = 0;                   // Gamepad1 bumper launcher adjustment this loop: +1 faster, -1 slower, 0 none
    protected int nectarSpeedSteps = 0;             // Gamepad2 bumper intake adjustment this loop: +1 faster, -1 slower, 0 none
    protected boolean pollenGatePending = false;    // Pollen launcher started with X; open its gate once at speed
    protected boolean nectarGatePending = false;    // Nectar launcher started with B; open its gate once at speed
    protected boolean pollenAtSpeed = false;        // Pollen launcher reached speed; waiting out RobotConstants.GATE_DELAY_MS
    protected boolean pollenFeeding = false;        // Gate feeds only while the pollen launcher is at speed (holds while it recovers)
    protected boolean nectarAtSpeed = false;        // Nectar launcher reached speed; waiting out RobotConstants.GATE_DELAY_MS
    protected boolean openedNectarGate = false;     // Nectar gate closed to feed once this launch (reset when the launcher is turned on)
    protected boolean nectarShotDone = false;       // First nectar shot dropped the speed; gate opened and left open until the next launch
    protected ElapsedTime pollenGateTimer = new ElapsedTime();  // Time since the pollen launcher reached speed
    protected ElapsedTime nectarGateTimer = new ElapsedTime();  // Time since the nectar launcher reached speed
    protected boolean drivingToShootingPosition = false;  // Following the path to the shooting position (both bumpers held)

    /**
     * Abstract method that subclasses must implement to provide alliance-specific configuration
     * @return AllianceConfig object with alliance-specific constants
     */
    protected abstract AllianceConfig getAllianceConfig();

    @Override
    public void runOpMode() throws InterruptedException {
        // INITIALIZATION PHASE (equivalent to init())
        // Get alliance-specific configuration
        allianceConfig = getAllianceConfig();

        // Initialize hardware components
        initializeHardware();

        // Init loop (equivalent to init_loop()): keep odometry live so the start pose can be checked
        String poseSource = PoseHolder.getCurrentPose() != null ? "Autonomous" : "Alliance home";
        while (opModeInInit()) {
            follower.update();

            Pose pose = follower.pose();
            telemetry.addData("Alliance", allianceConfig.getAllianceName());
            telemetry.addData("Status", "Initialized - Waiting for start");
            telemetry.addData("Pose Source", poseSource);
            telemetry.addData("Pose", String.format("(%.1f, %.1f, %.1f°)",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            telemetry.update();
        }

        // START PHASE (equivalent to start())
        if (isStopRequested()) return;

        // MAIN LOOP PHASE (equivalent to loop())
        while (opModeIsActive()) {
            // Update the follower to get current robot position and handle movement
            follower.update();

            // Cache fresh AprilTag data for this loop
            limelight.update();

            // MANUAL DRIVE CONTROL (GAMEPAD1)
            handleManualControl();

            // BUMPER SPEED ADJUSTMENT - gamepad1 for launchers, gamepad2 for intake
            readSpeedAdjustButtons();

            // LAUNCHER CONTROL (GAMEPAD1)
            handleLauncherControl();

            // INTAKE CONTROL (GAMEPAD2)
            handleIntakeControl();

            // BALL COUNTER: stop the intake when full, eject the opponent's color
            handleBallCounter();

            // GATE SERVO CONTROL (GAMEPAD1 dpad left = pollen, dpad right = nectar)
            handlePollenServo();
            handleNectarServo();
            handleStingerServo();
            handleLiftControl();

            handleShootingPosition();

            // TELEMETRY DISPLAY
            displayTelemetry();
        }

        // Final cleanup when the opmode stops
        stopAllMotors();
    }

    /**
     * Initialize hardware. Override (and call super) to add this robot's mechanisms.
     */
    protected void initializeHardware() {
        launcher = new LauncherUtil();
        launcher.init(hardwareMap);

        intake = new IntakeUtil();
        intake.init(hardwareMap);

        // Blue alliance ejects red balls, Red alliance ejects blue balls
        ballCounter = new BallCounterUtil();
        ballCounter.init(hardwareMap, intake, allianceConfig.isBlueAlliance());

        lift = new LiftUtil();
        lift.init(hardwareMap);

        servos = new ServoUtil();
        servos.init(hardwareMap);

        stinger = new FiveTurnServoUtil();
        stinger.init(hardwareMap);

        // Track only this alliance's goal AprilTag
        limelight = new LimelightUtil(hardwareMap);
        limelight.setTargetTagId(-1);
        limelight.setClusterMode(true);
        // Blue: RobotConstants.BLUE_GOAL_APRILTAG_IDS, Red: RobotConstants.RED_GOAL_APRILTAG_IDS
        limelight.setTargetCluster(allianceConfig.getAllianceName() + " Goal",
                allianceConfig.getTargetAprilTagIds());

        // Create the follower object using our robot's hardware configuration
        follower = Constants.create(hardwareMap);

        // Check if we have a pose from autonomous mode, otherwise use alliance config
        Pose startingPose = PoseHolder.getCurrentPose();
        if (startingPose != null) {
            // Use the pose from autonomous mode
            follower.setPose(startingPose);
            telemetry.addData("Status", "Using pose from autonomous mode");
            telemetry.addData("Starting Pose", String.format("(%.1f, %.1f, %.1f°)",
                startingPose.x(), startingPose.y(), Math.toDegrees(startingPose.heading())));
        } else {
            // Use the default alliance config pose
            follower.setPose(allianceConfig.getAllianceHomePose());
            telemetry.addData("Status", "Using default alliance config pose");
        }

        // Update the follower to get current robot position
        follower.update();
    }

    /**
     * Handles manual driver control with speed adjustment
     */
    protected void handleManualControl() {
        // Slow mode while right trigger is held
        slowMode = gamepad1.right_trigger > RobotConstants.TRIGGER_DEADBAND;
        double speedMultiplier = slowMode ? RobotConstants.SLOW_MODE_MULTIPLIER : 1.0;

        // Gamepad Y is negative when pushed up and Pedro strafe is positive to the left, so both are negated
        double forward = -applyDeadzone(gamepad1.left_stick_y) * speedMultiplier;   // Forward/backward movement
        double strafe = -applyDeadzone(gamepad1.left_stick_x) * speedMultiplier;    // Left/right strafe movement
        double turn = -applyDeadzone(gamepad1.right_stick_x) * speedMultiplier;     // Rotation

        // Back toggles goal align on/off; moving the right stick cancels it so the driver can take over
        if (gamepad1.backWasPressed()) {
            aligning = !aligning;
        }
        if (aligning && turn != 0) {
            aligning = false;
        }
        if (aligning) {
            // Limelight takes over rotation to face the goal
            turn = handleAlignToGoal(turn);
        } else {
            aligned = false;
            alignTargetHeading = null;  // next align starts from a fresh Limelight reading
        }

        // Path to the shooting position has control of the drivetrain - don't override it with the sticks
        if (drivingToShootingPosition) {
            return;
        }

        // Robot centric - robot moves relative to its current orientation
        lastDrivePowers = new DrivePowers(forward, strafe, turn);
        follower.manual(lastDrivePowers);
    }

    /**
     * Turns the robot to face the alliance goal AprilTag cluster.
     *
     * The Limelight only sets the target heading (current heading - tx). The turn itself is a PD loop on the
     * odometry heading, damped by the measured turn rate, so camera lag can't make it overshoot and shake:
     * - each reading is blended into the target with RobotConstants.ALIGN_TARGET_FILTER, smoothing the jumps in
     *   cluster tx when tags drop in and out of view
     * - readings are ignored while turning faster than ALIGN_MAX_UPDATE_OMEGA, when tx is out of date
     * - if the tag is lost, the robot keeps holding the last target heading
     *
     * @param driverTurn the driver's turn input, used before the goal has been seen
     * @return turn power to send to the follower
     */
    protected double handleAlignToGoal(double driverTurn) {
        double heading = follower.pose().heading();
        double omega = follower.twist().omega;

        if (limelight.hasTarget()) {
            double measuredTarget = heading - Math.toRadians(limelight.getTx());
            if (alignTargetHeading == null) {
                alignTargetHeading = measuredTarget;
            } else if (Math.abs(omega) < RobotConstants.ALIGN_MAX_UPDATE_OMEGA) {
                alignTargetHeading = alignTargetHeading
                    + RobotConstants.ALIGN_TARGET_FILTER * normalizeAngle(measuredTarget - alignTargetHeading);
            }
        }

        if (alignTargetHeading == null) {
            // Goal not seen yet - leave rotation to the driver so they can find it
            aligned = false;
            return driverTurn;
        }

        // Positive error = goal is to the left (counter-clockwise); positive turn power turns left
        double error = normalizeAngle(alignTargetHeading - heading);
        aligned = Math.abs(error) <= Math.toRadians(RobotConstants.ALIGN_TOLERANCE_DEG)
            && Math.abs(omega) < RobotConstants.ALIGN_SETTLED_OMEGA;
        if (aligned) {
            return 0.0;
        }

        double turnPower = RobotConstants.ALIGN_HEADING_KP * error - RobotConstants.ALIGN_HEADING_KD * omega;
        return Math.max(-RobotConstants.ALIGN_MAX_TURN_POWER, Math.min(RobotConstants.ALIGN_MAX_TURN_POWER, turnPower));
    }

    /**
     * Wraps an angle to [-pi, pi]
     */
    protected static double normalizeAngle(double angle) {
        while (angle > Math.PI) {
            angle -= 2 * Math.PI;
        }
        while (angle < -Math.PI) {
            angle += 2 * Math.PI;
        }
        return angle;
    }

    /**
     * Reads the bumper edges once per loop - gamepad1 bumpers adjust the launchers, gamepad2 bumpers the intake
     */
    protected void readSpeedAdjustButtons() {
        speedSteps = readBumperSteps(gamepad1);
        nectarSpeedSteps = readBumperSteps(gamepad2);
    }

    /**
     * Right bumper = faster (+1), left bumper = slower (-1); both pressed together cancel out
     */
    protected int readBumperSteps(Gamepad gamepad) {
        int steps = 0;
        if (gamepad.rightBumperWasPressed()) {
            steps++;
        }
        if (gamepad.leftBumperWasPressed()) {
            steps--;
        }
        return steps;
    }

    /**
     * Handles launcher control
     */
    protected void handleLauncherControl() {
        // Read every edge each loop so a stale press is never picked up later
        boolean xPressed = gamepad1.xWasPressed();
        boolean bPressed = gamepad2.xWasPressed();

        int speedChange = speedSteps * RobotConstants.LAUNCHER_SPEED_STEP;
        int nectarSpeed = nectarSpeedSteps * RobotConstants.LAUNCHER_SPEED_STEP;

        // Pollen launcher: X toggles on (near speed) / off; bumpers adjust speed while it is on
        if (xPressed) {
            if (launcher.isPollenOn()) {
                launcher.stopPollen();
                intake.stop();
                servos.openPollen();
                pollenGatePending = false;
                pollenAtSpeed = false;
                pollenFeeding = false;
                // Done shooting - stop goal align so the driver gets rotation back
                aligning = false;
                aligned = false;
                alignTargetHeading = null;
            } else {
                launcher.setPollenSpeed(RobotConstants.CENTER_POLLEN_LAUNCH_SPEED);
                pollenGatePending = true;
            }
        } else if (speedChange != 0 && launcher.isPollenOn()) {
            launcher.setPollenSpeed(adjustLauncherSpeed(launcher.getPollenTargetSpeed(), speedChange));
        }

        // Nectar launcher: B toggles on (near speed) / off; bumpers adjust speed while it is on
        if (bPressed) {
            if (launcher.isNectarOn()) {
                launcher.stopNectar();
                intake.stop();  // intake was kept on for the nectar launch
                servos.openNectar();
                nectarGatePending = false;
                nectarAtSpeed = false;
                openedNectarGate = false;
            } else {
                launcher.setNectarSpeed(RobotConstants.CENTER_NECTAR_LAUNCH_SPEED);
                nectarGatePending = true;
                // New launch: close the gate again once at speed, then open it after the first shot
                nectarAtSpeed = false;
                openedNectarGate = false;
                nectarShotDone = false;
            }
        } else if (nectarSpeed != 0 && launcher.isNectarOn()) {
            launcher.setNectarSpeed(adjustLauncherSpeed(launcher.getNectarTargetSpeed(), nectarSpeed));
        }

        // Keep the intake pulling in for the whole nectar launch (restarts it if anything stopped or reversed it;
        // leaves a running intake at its bumper-adjusted speed)
        if (launcher.isNectarOn() && intake.getTargetSpeed() <= 0) {
            intake.intake();
        }

        // Open each gate RobotConstants.GATE_DELAY_MS after its launcher (started with X / B) first reaches speed.
        // Non-blocking: the timer is checked every loop so driving keeps working during the wait
        if (pollenGatePending && !pollenAtSpeed
                && isLauncherAtSpeed(launcher.getPollenTargetSpeed(), launcher.getPollenVelocity())) {
            pollenAtSpeed = true;
            pollenGateTimer.reset();
        }
        if (pollenAtSpeed && pollenGateTimer.milliseconds() >= RobotConstants.GATE_DELAY_MS) {
            servos.closePollen();
            intake.intake();
            pollenGatePending = false;
            pollenAtSpeed = false;
            pollenFeeding = true;
        }
        // While feeding, hold the next ball (gate open) whenever a shot drags the launcher below speed,
        // and feed again (gate closed) once it has recovered - every ball leaves at the set speed
        if (pollenFeeding) {
            boolean atSpeed = launcher.isPollenAtSpeed();
            if (atSpeed && servos.isPollenOpen()) {
                servos.closePollen();
            } else if (!atSpeed && !servos.isPollenOpen()) {
                servos.openPollen();
            }
        }

        if (nectarGatePending && !nectarAtSpeed
                && isLauncherAtSpeed(launcher.getNectarTargetSpeed(), launcher.getNectarVelocity())) {
            nectarAtSpeed = true;
            nectarGateTimer.reset();
        }
        // Nectar launch: once at speed, close the gate (feed) one time...
        if (nectarAtSpeed && nectarGateTimer.milliseconds() >= RobotConstants.GATE_DELAY_MS && !openedNectarGate) {
            servos.closeNectar();
            //intake.intake();
            nectarGatePending = false;
            nectarAtSpeed = false;
            openedNectarGate = true;
            nectarGateTimer.reset();  // now times how long the gate has been closed
        }
        // ...and when the first shot drops the speed below tolerance, open the gate and leave it open until the
        // nectar launcher is turned on again. The gate must first stay closed NECTAR_GATE_MIN_CLOSED_MS: the gate
        // closes right as the speed crosses the lower tolerance, so velocity noise in the next loop would
        // otherwise read as a shot and reopen it before the servo even moved
        if (openedNectarGate && !nectarShotDone && launcher.isNectarOn()
                && nectarGateTimer.milliseconds() >= RobotConstants.NECTAR_GATE_MIN_CLOSED_MS
                && launcher.getNectarVelocity() < launcher.getNectarTargetSpeed()
                        * (1.0 - RobotConstants.LAUNCHER_VELOCITY_TOLERANCE_LOWER)) {
            servos.openNectar();
            nectarShotDone = true;
        }
    }

    /**
     * Adds speedChange to a running launcher's target speed, kept between one step and RobotConstants.LAUNCHER_MAX_SPEED
     * (never reaches 0, so slowing down never turns the launcher off - use X / B for that)
     */
    protected int adjustLauncherSpeed(int currentSpeed, int speedChange) {
        int newSpeed = currentSpeed + speedChange;
        return Math.max(RobotConstants.LAUNCHER_SPEED_STEP, Math.min(RobotConstants.LAUNCHER_MAX_SPEED, newSpeed));
    }

    /**
     * Handles intake control
     */
    protected void handleIntakeControl() {
        // Read every edge each loop so a stale press is never picked up later
        boolean intakePressed = gamepad2.yWasPressed();
        boolean outtakePressed = gamepad2.aWasPressed();

        // Direction comes from the sign, since bumpers can move the speed off the default values
        int currentSpeed = intake.getTargetSpeed();

        // The driver takes over from an automatic eject
        if (intakePressed || outtakePressed) {
            ballCounter.cancelEject();
        }

        // Gamepad2 Y toggles intake on/off; switches straight from outtake to intake if outtake is running
        if (intakePressed) {
            if (currentSpeed > 0) {
                intake.stop();
            } else {
                intake.intake();
            }
        } else if (outtakePressed) {
            // Gamepad2 A toggles outtake on/off; switches straight from intake to outtake if intake is running
            if (currentSpeed < 0) {
                intake.stop();
            } else {
                intake.outtake();
            }
        }
    }

    /**
     * Ball counter: counts balls while collecting, stops the intake at RobotConstants.BALL_MAX_COUNT and ejects
     * the opponent's color. Off while the pollen launcher is on, so balls fed to it are not counted or ejected,
     * and reset to 0 when the pollen launcher turns off. One ball is taken off when the nectar launcher turns off.
     * Gamepad2 back resets the count.
     */
    protected void handleBallCounter() {
        if (gamepad2.backWasPressed()) {
            ballCounter.resetCount();
        }
        // Pollen launcher just turned off (any way): done shooting, the robot is empty again
        boolean pollenOn = launcher.isPollenOn();
        if (pollenWasOn && !pollenOn) {
            ballCounter.resetCount();
        }
        pollenWasOn = pollenOn;

        // Nectar launcher just turned off: it shot one ball
        boolean nectarOn = launcher.isNectarOn();
        if (nectarWasOn && !nectarOn && ballCounter.getTotal() > 0) {
            ballCounter.decrementCount();
        }
        nectarWasOn = nectarOn;

        // Off while either launcher is on: balls fed to a launcher are not counted or ejected, and the counter
        // must not stop the intake that the nectar launch keeps on
        ballCounter.setEnabled(!pollenOn && !nectarOn);
        ballCounter.update();
    }

    /**
     * Gamepad1 dpad left toggles the pollen gate servo open/closed
     */
    protected void handlePollenServo() {
        if (gamepad1.dpadLeftWasPressed()) {
            pollenFeeding = false;  // Manual gate control overrides speed-gated feeding until the next X start
            servos.togglePollen();
        }
    }

    /**
     * Gamepad2 B toggles the stinger open/closed
     */
    protected void handleStingerServo() {
        if (gamepad2.bWasPressed()) {
            stinger.toggle();
        }
    }

    /**
     * Gamepad2 dpad up raises the lift and dpad down lowers it while held; releasing both stops (and brakes) the lift
     */
    protected void handleLiftControl() {
        if (gamepad2.dpad_up && !gamepad2.dpad_down) {
            lift.up();
        } else if (gamepad2.dpad_down && !gamepad2.dpad_up) {
            lift.down();
        } else if (lift.isOn()) {
            lift.stop();
        }
    }

    /**
     * Gamepad2 dpad left toggles the nectar gate servo open/closed (manual override; nothing resets it until
     * the nectar launcher is turned off)
     */
    protected void handleNectarServo() {
        if (gamepad2.dpadLeftWasPressed()) {
            servos.toggleNectar();
        }
    }

    /**
     * Both gamepad1 bumpers held inside the shooting zone (RobotConstants.SHOOTING_ZONE_*) drives the robot to
     * the shooting position (RobotConstants.SHOOTING_POSITION_*). The zone is only checked when the drive starts;
     * releasing either bumper cancels it and hands the drivetrain back to the sticks.
     */
    protected void handleShootingPosition(){
        boolean bothBumpers = gamepad1.left_bumper && gamepad1.right_bumper;
        if(bothBumpers)
            telemetry.addData("Shooting Position", follower.isBusy() ? "DRIVING" : "ARRIVED");
    }

    /**
     * Adds speedChange to the running intake's speed magnitude, keeping its direction (intake or outtake).
     * Kept between one step and RobotConstants.INTAKE_ADJUST_MAX_SPEED (never reaches 0, so slowing down
     * never turns the intake off - use gamepad2 Y / A for that)
     */
    protected int adjustIntakeSpeed(int currentSpeed, int speedChange) {
        int newMagnitude = Math.abs(currentSpeed) + speedChange;
        newMagnitude = Math.max(RobotConstants.INTAKE_SPEED_STEP, Math.min(RobotConstants.INTAKE_ADJUST_MAX_SPEED, newMagnitude));
        return currentSpeed < 0 ? -newMagnitude : newMagnitude;
    }

    /**
     * Displays telemetry information
     */
    protected void displayTelemetry() {
        Pose currentPose = follower.pose();
        telemetry.addData("Alliance", allianceConfig.getAllianceName());
        telemetry.addData("Current Position", String.format("(%.1f, %.1f)", currentPose.x(), currentPose.y()));
        telemetry.addData("Current Heading", String.format("%.1f°", normalizeAngleTo360(Math.toDegrees(currentPose.heading()))));
        telemetry.addData("Slow Mode", slowMode ? "ACTIVE" : "OFF");
        telemetry.addData("Drive Powers", String.format("fwd:%.2f str:%.2f turn:%.2f",
            lastDrivePowers.forward(), lastDrivePowers.strafe(), lastDrivePowers.turn()));
        telemetry.addData("Raw Sticks", String.format("LX:%.2f LY:%.2f RX:%.2f",
            gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x));
        telemetry.addData("Goal Align", !aligning ? "OFF"
            : alignTargetHeading == null ? "NO TAG"
            : (aligned ? "ALIGNED" : "TURNING") + (limelight.hasTarget() ? "" : " (tag lost, holding)"));
        if (aligning && alignTargetHeading != null) {
            telemetry.addData("Align Target / Error", String.format("%.1f° / %.1f°",
                Math.toDegrees(alignTargetHeading),
                Math.toDegrees(normalizeAngle(alignTargetHeading - follower.pose().heading()))));
        }

        // Launcher status (each motor is controlled separately)
        telemetry.addData("Pollen Launcher", launcherStatus(launcher.isPollenOn(),
            launcher.getPollenTargetSpeed(), launcher.getPollenVelocity()));
        telemetry.addData("Nectar Launcher", launcherStatus(launcher.isNectarOn(),
            launcher.getNectarTargetSpeed(), launcher.getNectarVelocity()));

        // Intake status
        int intakeSpeed = intake.getTargetSpeed();
        telemetry.addData("Intake", intakeSpeed == RobotConstants.INTAKE_STOP_SPEED ? "OFF" :
            String.format("%s (%d)", intakeSpeed < 0 ? "REVERSE" : "ON", intakeSpeed));
        telemetry.addData("Intake Velocity", String.format("%.0f ticks/sec", intake.getVelocity()));
        ballCounter.addTelemetry(telemetry);

        // Gate servo status
        telemetry.addData("Pollen Gate", servos.isPollenOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Nectar Gate", servos.isNectarOpen() ? "OPEN" : "CLOSED");

        // Limelight status
        telemetry.addData("Limelight", limelight.getStatusString());
        telemetry.addData("Cluster Mode", limelight.isClusterMode() ? "ON" : "OFF");
        telemetry.addData("Target Cluster", "%s [%s]",
            limelight.getTargetClusterName() == null ? "Any" : limelight.getTargetClusterName(),
            allianceConfig.getTargetAprilTagIds());
        if (limelight.hasTarget()) {
            if (limelight.isTrackingCluster()) {
                telemetry.addData("Cluster", limelight.getTrackedClusterName());
                telemetry.addData("Tags Found", "%d%% %s",
                    limelight.getClusterPercentFound(), limelight.getClusterTagIds());
            }
            telemetry.addData("Target ID", limelight.getTrackedTagId());
            telemetry.addData("Goal Distance", String.format("%.1f in", limelight.getDistanceToTargetInches()));
            telemetry.addData("Goal Height", String.format("%.1f in", limelight.getHeightToTargetInches()));
            telemetry.addData("Goal tx", String.format("%.1f°", limelight.getTx()));
            telemetry.addData("Target Area", String.format("%.2f", limelight.getTargetArea()));
        }

        telemetry.addData("Gamepad1 Controls", String.format("X=Pollen On(%d)/Off, B=Nectar On/Off, RB=+%d, LB=-%d, RT=Slow, LB+RB=Shoot Pos, Back=Align On/Off, DpadL=Pollen Gate, DpadR=Nectar Gate",
            RobotConstants.NEAR_LAUNCH_SPEED, RobotConstants.LAUNCHER_SPEED_STEP, RobotConstants.LAUNCHER_SPEED_STEP));
        telemetry.addData("Intake Controls", String.format("GP2 Y=Intake On/Off, GP2 A=Outtake On/Off, GP2 RB=+%d, GP2 LB=-%d",
            RobotConstants.INTAKE_SPEED_STEP, RobotConstants.INTAKE_SPEED_STEP));
        telemetry.addData("Gamepad2 Controls", "Y=Intake, A=Outtake, RB/LB=Intake Speed, DpadUp/Down=Lift");
        telemetry.update();
    }

    /**
     * Telemetry text for one launcher motor, e.g. "ON (2080) AT SPEED - 2075 ticks/sec"
     */
    protected String launcherStatus(boolean on, int targetSpeed, double velocity) {
        if (!on) {
            return String.format("OFF - %.0f ticks/sec", velocity);
        }
        return String.format("ON (%d) %s - %.0f ticks/sec", targetSpeed,
            isLauncherAtSpeed(targetSpeed, velocity) ? "AT SPEED" : "WAITING", velocity);
    }

    /**
     * Checks if a launcher motor velocity is within tolerance of the target speed
     * (asymmetric: RobotConstants.LAUNCHER_VELOCITY_TOLERANCE_LOWER below, _UPPER above)
     */
    protected boolean isLauncherAtSpeed(int targetSpeed, double velocity) {
        return LauncherUtil.isAtSpeed(targetSpeed, velocity);
    }

    /**
     * Stop all mechanisms and the drivetrain. Override (and call super) to stop this robot's mechanisms.
     */
    protected void stopAllMotors() {
        launcher.stop();
        intake.stop();
        lift.stop();
        limelight.stop();
        follower.stop();
    }

    /**
     * Zero out small joystick values
     */
    protected double applyDeadzone(double value) {
        return Math.abs(value) < RobotConstants.STICK_DEADZONE ? 0.0 : value;
    }

    /**
     * Normalizes an angle to be within [0°, 360°) range for display purposes
     */
    protected double normalizeAngleTo360(double angleDegrees) {
        while (angleDegrees < 0) {
            angleDegrees += 360;
        }
        while (angleDegrees >= 360) {
            angleDegrees -= 360;
        }
        return angleDegrees;
    }
}
