package org.firstinspires.ftc.teamcode.opmodes.auton.blue;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.opmodes.AllianceConfig;
import org.firstinspires.ftc.teamcode.opmodes.auton.BaseLinearAutonomous;

import java.util.ArrayList;
import java.util.List;

/**
 * Blue Alliance side-launch autonomous (AF - audience facing), launchers at the side launch speeds:
 * 1. Spin up the pollen launcher, open the pollen gate and fire, then stop it
 * 2. Spin up the nectar launcher, open the nectar gate and fire, then stop it
 * 3. Close both gates
 * 4. Return to auton end position (AUTON_END)
 *
 * Alliance-specific poses come from AllianceConfig / LaunchTarget; the sequence itself is shared logic.
 */

@Autonomous(name = "Blue-SideLaunch-AF", group = "Blue-SideLaunch-AF")
@Disabled
public class BlueSideLaunchAutonomousAF extends BaseLinearAutonomous {

    @Override
    protected AllianceConfig getAllianceConfig() {
        return AllianceConfig.createBlueAllianceConfigAFSideLaunch();
    }

    @Override
    protected List<StateNode> buildStateSequence() {
        List<StateNode> sequence = new ArrayList<>();

        // Start launcher motors
        sequence.add(state(AutonomousState.START_POLLEN_LAUNCHER));
        sequence.add(state(AutonomousState.WAIT_POLLEN_AT_SPEED));  // go as soon as it's at speed
        sequence.add(feedPollen(4000));  // feed only while at speed; gate holds while it recovers
        sequence.add(state(AutonomousState.STOP_POLLEN_LAUNCHER));
        sequence.add(state(AutonomousState.STOP_INTAKE));
        // Return to auton end position
        sequence.add(state(AutonomousState.RETURN_HOME));
        return sequence;
    }
}
