package org.firstinspires.ftc.teamcode.opmodes.auton.red;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.opmodes.AllianceConfig;
import org.firstinspires.ftc.teamcode.opmodes.RobotConstants;
import org.firstinspires.ftc.teamcode.opmodes.auton.BaseLinearAutonomous;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;

/**
 * Red Alliance center autonomous (AF):
 * 1. Spin up the pollen launcher, close the pollen gate and feed with the intake (timed, no Limelight)
 * 2. Stop the launcher and intake, then open the pollen gate
 * 3. Return to auton end position (AUTON_END)
 *
 * Alliance-specific poses come from AllianceConfig / LaunchTarget; the sequence itself is shared logic.
 */
@Autonomous(name = "Red-Center-SF-Flower", group = "Red-Center-SF")
@Disabled
public class RedCenterAutonomousSFFlower extends BaseLinearAutonomous {

    @Override
    protected AllianceConfig getAllianceConfig() {
        return AllianceConfig.createRedAllianceConfigSF();
    }

    @Override
    protected List<StateNode> buildStateSequence() {
        List<StateNode> sequence = new ArrayList<>();

        // Start launcher motors
        sequence.add(state(AutonomousState.WAIT_FOR_TIP));
        sequence.add(state(AutonomousState.START_POLLEN_LAUNCHER));
        sequence.add(feedPollen(4000));  // feed only while at speed; gate holds while it recovers
        sequence.add(state(AutonomousState.STOP_POLLEN_LAUNCHER));
        sequence.add(state(AutonomousState.STOP_INTAKE));
        sequence.add(state(AutonomousState.GO_TO_FLOWER));
        sequence.add(state(AutonomousState.OPEN_STINGER));
        sequence.add(state(AutonomousState.START_INTAKE));
        sequence.add(waitMs(1000));
        sequence.add(state(AutonomousState.MOVE_INTO_FLOWER));
        sequence.add(wiggleInFlower(4000));  // back and forth 1" with the intake on
        sequence.add(state(AutonomousState.MOVE_BACK_FROM_FLOWER));
        sequence.add(state(AutonomousState.CLOSE_STINGER));
        sequence.add(state(AutonomousState.GO_FRONT_OF_HIVE));
        sequence.add(state(AutonomousState.START_POLLEN_LAUNCHER));
        sequence.add(feedPollen(4000));
        sequence.add(state(AutonomousState.STOP_POLLEN_LAUNCHER));
        sequence.add(state(AutonomousState.STOP_INTAKE));
        // Return to auton end position
        sequence.add(state(AutonomousState.RETURN_HOME));
        return sequence;
    }

    /**
     * Park from the launch spot in front of the hive (~(55, 9, 90°)) to AUTON_END (12, 96, 90°).
     * The default park() curve cuts diagonally past the hive's corner (~x = 48), so here the robot first
     * slides left along its starting row, gets onto the wall line, and only then drives up to park.
     */
    @Override
    protected Path park() {
        Pose start = follower.pose();
        Pose end = allianceConfig.getAutonEndPose();
        double startHrading = Math.toDegrees(start.heading());
        // Push the control points away from the nearest side wall (x = 0 for Red, x = 144 for Blue)
        Pose control1 = new Pose(start.x() , start.y()-10, 0);  // Bezier control points; their headings are unused
        //Pose control2 = new Pose(end.x()+12 , end.y()-50, 0);

        return Paths.curve(start, control1, end)
                .linear(start, end)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.TEST_PATH_SPEED));    }

    /**
     * GO_TO_FLOWER: curve from the launch spot to the flower target (the base class follows it and waits)
     */
    @Override
    protected Path goToFlowerPath() {
        Pose start = follower.pose();
        Pose end = allianceConfig.getFlowerTarget();
        // Push the control points away from the nearest side wall (x = 0 for Red, x = 144 for Blue)
        Pose control1 = new Pose(start.x() , start.y()+RobotConstants.PARK_WALL_CLEARANCE_IN, 0);  // Bezier control points; their headings are unused
        //Pose control2 = new Pose(end.x()+12 , end.y()-50, 0);

        return Paths.curve(start, control1, end)
                .linear(start, end)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.SLOW_PATH_SPEED));
    }

    /**
     * GO_FRONT_OF_HIVE: back from the flower to the launch spot in front of the hive
     */
    @Override
    protected Path frontOfHivePath() {
        Pose start = follower.pose();
        Pose end = allianceConfig.getFrontOfHiveTarget();
        Pose control1 = new Pose(start.x()+RobotConstants.PARK_FLOWER_CLEARANCE_IN , start.y()-RobotConstants.PARK_FLOWER_CLEARANCE_IN, 0);  // Bezier control points; their headings are unused

        return Paths.curve(start, control1, end)
                .linear(start, end)
                .with(Constants.foresightConfig.maxPathSpeed.at(RobotConstants.SLOW_PATH_SPEED));
    }
}
