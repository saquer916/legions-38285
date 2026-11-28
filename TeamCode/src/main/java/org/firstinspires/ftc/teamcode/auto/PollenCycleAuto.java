package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.paths.PoseStorage;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldConstants;
import org.firstinspires.ftc.teamcode.vision.BallDetection;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.auto.LimelightPollenAuto.CAMERA_FORWARD;
import static org.firstinspires.ftc.teamcode.auto.LimelightPollenAuto.CAMERA_LEFT;
import static org.firstinspires.ftc.teamcode.auto.LimelightPollenAuto.MAX_BALL_DISTANCE;

// The cycle auto (PollenCycle) on the real robot. One subclass per alliance and HIVE tilt; pick the one that matches
// the field before the match.
public abstract class PollenCycleAuto extends OpMode {
    private final Alliance alliance;
    private final boolean farCellUp;
    private Robot robot;
    private BallDetection balls;
    private PollenCycle cycle;

    protected PollenCycleAuto(Alliance alliance, boolean farCellUp) {
        this.alliance = alliance;
        this.farCellUp = farCellUp;
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        robot.shooter.setAlliance(alliance);
        robot.shooter.setFarCellUp(farCellUp);
        balls = new BallDetection(hardwareMap, alliance);
        cycle = new PollenCycle(new RobotIo(), alliance, farCellUp);
    }

    @Override
    public void init_loop() {
        telemetry.addData("Auto", "%s, %s CELL up", alliance, farCellUp ? "far" : "audience");
        telemetry.addData("Place robot at", FieldConstants.startPose(alliance));
        telemetry.addData("Shooting spot", cycle.spot());
        telemetry.addData("Limelight", balls.isCameraConnected() ? "connected" : "NOT CONNECTED");
        if (!robot.gate.isConnected()) telemetry.addData("Gate servo", "NOT IN CONFIG");
    }

    @Override
    public void start() {
        PoseStorage.alliance = alliance;
        cycle.start();
    }

    @Override
    public void loop() {
        balls.update();
        cycle.loop();
        robot.update();
        telemetry.addData("Step", cycle.step());
        telemetry.addData("Time", "%.1f", cycle.matchTime());
        telemetry.addData("Pose", robot.follower.pose());
        telemetry.addData("Cycle", cycle.summary());
        telemetry.addData("Flywheel rpm", "%.0f / %.0f", robot.shooter.flywheel.getRpm(), robot.shooter.flywheel.getTargetRpm());
    }

    @Override
    public void stop() {
        balls.close();
    }

    private class RobotIo implements PollenCycle.Io {
        @Override public Follower follower() { return robot.follower; }
        @Override public void setSpinning(boolean on) { robot.shooter.setSpinning(on); }
        @Override public void aim(boolean on) { robot.shooter.setTracking(on); }
        @Override public boolean shooterReady() { return robot.shooter.isReady(); }
        @Override public void feed() { robot.feeder.feed(); }
        @Override public double secondsSinceShot() { return robot.feeder.secondsSinceShot(); }
        @Override public void stopFeeding() { robot.feeder.stop(); }

        @Override
        public void intake(boolean on) {
            robot.intake.setState(on ? Intake.State.IN : Intake.State.OFF);
            robot.transfer.setState(on ? Transfer.State.STAGE : Transfer.State.OFF);
        }

        @Override
        public List<Pose> visibleBalls(Pose pose) {
            List<Pose> out = new ArrayList<>();
            double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
            for (LLResultTypes.DetectorResult d : balls.getDetections()) {
                if (!d.getClassName().equals("yellow_pollen")) continue;
                double forward = balls.getForwardDistance(d);
                if (Double.isNaN(forward) || forward <= 0 || forward > MAX_BALL_DISTANCE) continue;
                double rx = CAMERA_FORWARD + forward, ry = CAMERA_LEFT + balls.getLeftDistance(d);
                out.add(new Pose(pose.x() + rx * cos - ry * sin, pose.y() + rx * sin + ry * cos));
            }
            return out;
        }
    }
}
