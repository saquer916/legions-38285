package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.ShootPreloadAuto;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldConstants;

import java.util.List;

// Shoot Preload's drive path on the bare drivetrain (no shooter hardware needed): stands in the start corner for
// SHOOT_TIME in place of spin-up and feeding, then drives out of the corner like the real auto.
@Autonomous(name = "Mock Shoot Preload", group = "Test")
public class MockShootPreloadAuto extends OpMode {
    public static double SHOOT_TIME = 4.0;     // s standing still in place of spinning up and feeding

    private enum Step { SHOOT, LEAVE, DONE }

    private Follower follower;
    private List<LynxModule> hubs;
    private Alliance alliance = Alliance.RED;
    private Pose leavePose;
    private Step step = Step.SHOOT;
    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        follower = Constants.create(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) alliance = Alliance.BLUE;
        if (gamepad1.b) alliance = Alliance.RED;
        telemetry.addData("Alliance (X blue / B red)", alliance);
        telemetry.addData("Place robot at", FieldConstants.startPose(alliance));
    }

    @Override
    public void start() {
        Pose start = FieldConstants.startPose(alliance);
        follower.setPose(start);
        follower.hold(start);
        double d = ShootPreloadAuto.LEAVE_DISTANCE;
        leavePose = new Pose(start.x() + d * Math.cos(start.heading()), start.y() + d * Math.sin(start.heading()), start.heading());
        timer.reset();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        follower.update();
        Pose pose = follower.pose();
        switch (step) {
            case SHOOT:
                if (timer.seconds() > SHOOT_TIME) {
                    follower.hold(leavePose);
                    step = Step.LEAVE;
                    timer.reset();
                }
                break;
            case LEAVE:
                if (pose.distance(leavePose) < ShootPreloadAuto.LEAVE_TOLERANCE || timer.seconds() > ShootPreloadAuto.LEAVE_TIMEOUT) step = Step.DONE;
                break;
            default:
                break;
        }
        telemetry.addData("Step", step == Step.SHOOT ? "SHOOT (pretend, standing still)" : step);
        telemetry.addData("Pose", pose);
        if (step != Step.SHOOT) telemetry.addData("Leave target", leavePose);
    }
}
