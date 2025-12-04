package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.util.Timer;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous
public class AUTOTEST extends OpMode {

    private Follower follower;
    private Timer pathTimer,opModeTimer;

    public enum PathState {
        // START POSITON_END POSITION
        // DRIVE > MOVEMOVENT STATE
        // SHOOT > ATTEMPT TO SCORE THE ARTIFACT

        DRIVE_STARTPOS_SHOOT_POS,

        SHOOT_PRELOAD,


        DRIVE_STARTPOS_END,

        driveshoottwoPos,

        driveshootThreePos


    }


    PathState pathState;

    private final Pose startPose = new Pose(85.05418512144792,8.24499143568341,Math.toRadians(90));

    private final Pose PoseTwo = new Pose(83.15882723573318,84.53314633570075,Math.toRadians(0));

    private final Pose PoseThree = new Pose(132.20121252860147,84.53314633570075,Math.toRadians(0));

    private final Pose PoseFour = new Pose(82.44806802859017,84.7700660714151,Math.toRadians(0));

    private PathChain driveStartPosShootPos,driveshootPosEndPos,driveshootThreePos,driveshootFourPos;

    public void buildPaths() {

        driveStartPosShootPos =follower.pathBuilder()
                .addPath(new BezierLine(startPose,PoseTwo))
                .setLinearHeadingInterpolation(startPose.getHeading(),PoseTwo.getHeading())
                .build();
        driveshootPosEndPos = follower.pathBuilder()
                .addPath(new BezierLine(PoseTwo, PoseThree))
                .setLinearHeadingInterpolation(PoseTwo.getHeading(), PoseThree.getHeading())
                .build();
        driveshootThreePos = follower.pathBuilder()
                .addPath(new BezierLine(PoseThree, PoseTwo))
                .setLinearHeadingInterpolation(PoseThree.getHeading(), PoseTwo.getHeading())
                .build();

        driveshootFourPos = follower.pathBuilder()
                .addPath(new BezierLine(PoseTwo, PoseFour))
                .setLinearHeadingInterpolation(PoseTwo.getHeading(), PoseFour.getHeading())
                .build();

    }

    public void statePathUpdate (){
        switch (pathState){
            case DRIVE_STARTPOS_SHOOT_POS:
                follower.followPath(driveStartPosShootPos,true);
                setPathState(PathState.SHOOT_PRELOAD);
                pathState = PathState.SHOOT_PRELOAD;
                break;
            case SHOOT_PRELOAD:

                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 5){
                    follower.followPath(driveshootPosEndPos,true);
                    setPathState(PathState.driveshoottwoPos);

                    telemetry.addLine();
                }
                break;
            case driveshoottwoPos:

                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 5){
                    follower.followPath(driveshootThreePos,true);
                    setPathState(PathState.driveshootThreePos);

                    telemetry.addLine();
                }
                break;
            case driveshootThreePos:

                if (!follower.isBusy() || pathTimer.getElapsedTimeSeconds() > 5){
                    follower.followPath(driveshootFourPos,true);
                    setPathState(PathState.DRIVE_STARTPOS_END);

                    telemetry.addLine();
                }
                break;
            case DRIVE_STARTPOS_END:
                if (!follower.isBusy() ){
                    telemetry.addLine("DONE");
                }
            default:
                telemetry.addLine();
                break;

        }



    }

    public void  setPathState(PathState newState){
        pathState = newState;
        pathTimer.resetTimer();

    }

    @Override
    public void init() {
        pathState = PathState.DRIVE_STARTPOS_SHOOT_POS;
        pathTimer = new Timer();
        opModeTimer = new Timer();

        follower = Constants.createFollower(hardwareMap);

        buildPaths();
        follower.setPose(startPose);


    }

    public void start(){
        opModeTimer.resetTimer();
        setPathState(pathState);

    }

    @Override
    public void loop() {
        follower.update();
        statePathUpdate();

        telemetry.addData("path state",pathState.toString());
        telemetry.addData("x",follower.getPose().getY());
        telemetry.addData("y",follower.getPose().getY());
        telemetry.addData("heading",follower.getPose().getHeading());
        telemetry.addData("Path time",pathTimer.getElapsedTimeSeconds());


    }
}
