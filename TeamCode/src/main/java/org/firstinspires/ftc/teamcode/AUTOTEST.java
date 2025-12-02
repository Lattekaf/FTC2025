package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.util.Timer;
@TeleOp
public class AUTOTEST extends OpMode {

    private Follower follower;
    private Timer pathTimer,opModeTimer;

    public enum PathState {
        // START POSITON_END POSITION
        // DRIVE > MOVEMOVENT STATE
        // SHOOT > ATTEMPT TO SCORE THE ARTIFACT
    }

    @Override
    public void init() {


    }

    @Override
    public void loop() {

    }
}
