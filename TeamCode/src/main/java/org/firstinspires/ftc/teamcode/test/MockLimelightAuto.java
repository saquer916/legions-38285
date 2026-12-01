package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.auto.LimelightPollenAuto.*;

// Limelight Pollen's drive path on the bare drivetrain: no shooter, intake or Limelight needed. Pretend POLLEN sit where
// the simulator puts them (mirrored for blue); the robot only "sees" one when the real Limelight could (inside its
// field of view, 10-60 in ahead), then runs the real auto's aim / leave / search / pick-up / shoot sequence with the
// real auto's settings. Shooting is pretend: it stands still for AIM_TIME + FEED_TIME.
@Autonomous(name = "Mock Limelight Pollen", group = "Test")
public class MockLimelightAuto extends OpMode {
    public static double AIM_TIME = 2.0;            // s in place of turret slew + spin-up (the real auto waits up to 5 s)
    public static double FEED_TIME_MOCK = 1.5;      // s in place of feeding
    public static double HALF_FOV = Math.toRadians(27);     // Limelight 3A horizontal field of view / 2
    public static double MIN_SEEN = 10;             // in: closer than this the ball is under the camera's view

    // Red-half POLLEN as the simulator places them (field inches)
    private static final double[][] RED_BALLS = {{30, 20}, {36, 20}, {42, 20}, {20, 60}, {24, 96}, {40, 110}, {54, 40},
            {32, 48}, {16, 30}, {44, 64}, {28, 120}, {50, 100}};

    private enum Step { AIM, FEED, LEAVE, SEARCH, DRIVE_TO_BALL, DONE }

    private Follower follower;
    private List<LynxModule> hubs;
    private Alliance alliance = Alliance.RED;
    private boolean farCellUp = true;
    private final List<Pose> balls = new ArrayList<>();
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private Step step = Step.AIM;
    private Pose ball, approach, leaveTarget;
    private int searchSteps, pickups, shots;
    private boolean leftStart = false;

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
        if (gamepad1.a) farCellUp = true;
        if (gamepad1.y) farCellUp = false;
        telemetry.addData("Alliance (X blue / B red)", alliance);
        telemetry.addData("Raised CELL (A far / Y audience)", farCellUp ? "far" : "audience");
        telemetry.addData("Place robot at", FieldConstants.startPose(alliance));
        telemetry.addData("Needs", "a clear half field: it drives to pretend POLLEN on your side");
    }

    @Override
    public void start() {
        for (double[] b : RED_BALLS) {
            Pose p = new Pose(b[0], b[1]);
            balls.add(alliance == Alliance.RED ? p : FieldConstants.rotate180(p));
        }
        Pose start = FieldConstants.startPose(alliance);
        follower.setPose(start);
        matchTimer.reset();
        startAim(start);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        follower.update();
        Pose pose = follower.pose();

        if (step != Step.DONE && matchTimer.seconds() > STOP_TIME) {
            follower.hold(pose);
            step = Step.DONE;
        }
        switch (step) {
            case AIM:
                if (timer.seconds() > AIM_TIME) next(Step.FEED);
                break;
            case FEED:
                if (timer.seconds() > FEED_TIME_MOCK) {
                    shots++;
                    if (matchTimer.seconds() > LAST_PICKUP_TIME) {
                        follower.hold(pose);
                        next(Step.DONE);
                    } else if (!leftStart) {
                        // Rotating in the start corner would hit the walls, so drive out first.
                        leftStart = true;
                        leaveTarget = new Pose(pose.x() + LEAVE_DISTANCE * Math.cos(pose.heading()), pose.y() + LEAVE_DISTANCE * Math.sin(pose.heading()), pose.heading());
                        follower.hold(leaveTarget);
                        next(Step.LEAVE);
                    } else {
                        startSearch(pose);
                    }
                }
                break;
            case LEAVE:
                if (pose.distance(leaveTarget) < ARRIVE_TOLERANCE || timer.seconds() > DRIVE_TIMEOUT) startSearch(pose);
                break;
            case SEARCH:
                Pose found = nearestVisible(pose);
                if (found != null) {
                    driveTo(found, pose);
                    next(Step.DRIVE_TO_BALL);
                } else if (matchTimer.seconds() > LAST_PICKUP_TIME) {
                    startAim(pose);
                } else if (timer.seconds() > SEARCH_DWELL) {
                    if (++searchSteps > SEARCH_STEPS) {
                        startAim(pose);
                    } else {
                        follower.hold(pose.withHeading(pose.heading() + SEARCH_STEP));
                        timer.reset();
                    }
                }
                break;
            case DRIVE_TO_BALL:
                if (pose.distance(approach) < ARRIVE_TOLERANCE || timer.seconds() > DRIVE_TIMEOUT) {
                    balls.remove(ball);                 // picked up
                    pickups++;
                    if (pickups % BALLS_PER_TRIP == 0 || matchTimer.seconds() > LAST_PICKUP_TIME) startAim(pose);
                    else startSearch(pose);
                }
                break;
            default:
                break;
        }

        telemetry.addData("Step", step);
        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Picked up / shooting stops", "%d / %d", pickups, shots);
        telemetry.addData("Pose", pose);
        if (step == Step.DRIVE_TO_BALL) telemetry.addData("Going to ball at", ball);
        telemetry.addData("Pretend balls left", balls.size());
    }

    private void next(Step s) {
        step = s;
        timer.reset();
    }

    // Like the real auto: stay put if the turret can face the raised CELL, otherwise turn the robot first.
    private void startAim(Pose pose) {
        Pose cell = FieldConstants.raisedCell(alliance, farCellUp);
        double toCell = Math.atan2(cell.y() - pose.y(), cell.x() - pose.x());
        double turret = AngleUnit.normalizeRadians(toCell - pose.heading() - Shooter.TURRET_ZERO_HEADING);
        boolean canReach = turret >= Turret.MIN_ANGLE && turret <= Turret.MAX_ANGLE;
        follower.hold(canReach ? pose : pose.withHeading(toCell - Shooter.TURRET_ZERO_HEADING));
        next(Step.AIM);
    }

    private void startSearch(Pose pose) {
        searchSteps = 0;
        follower.hold(pose);
        next(Step.SEARCH);
    }

    // Same approach as the real auto: drive so the roller passes OVERDRIVE inches beyond the ball, facing it.
    private void driveTo(Pose target, Pose pose) {
        ball = target;
        double heading = Math.atan2(target.y() - pose.y(), target.x() - pose.x());
        double back = INTAKE_REACH - OVERDRIVE;
        approach = new Pose(target.x() - back * Math.cos(heading), target.y() - back * Math.sin(heading), heading);
        follower.hold(approach);
    }

    // Nearest pretend ball the Limelight could see from here, with the real auto's reach rules.
    private Pose nearestVisible(Pose pose) {
        double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
        double camX = pose.x() + CAMERA_FORWARD * cos - CAMERA_LEFT * sin, camY = pose.y() + CAMERA_FORWARD * sin + CAMERA_LEFT * cos;
        Pose best = null;
        double bestDistance = Double.MAX_VALUE;
        for (Pose b : balls) {
            double dx = b.x() - camX, dy = b.y() - camY;
            double forward = dx * cos + dy * sin, left = -dx * sin + dy * cos;
            if (forward < MIN_SEEN || forward > MAX_BALL_DISTANCE || Math.abs(Math.atan2(left, forward)) > HALF_FOV) continue;
            if (!reachable(b)) continue;
            double d = Math.hypot(b.x() - pose.x(), b.y() - pose.y());
            if (d < bestDistance) {
                bestDistance = d;
                best = b;
            }
        }
        return best;
    }

    private boolean reachable(Pose b) {
        double size = FieldConstants.FIELD_SIZE, centre = size / 2;
        if (b.x() < WALL_MARGIN || b.x() > size - WALL_MARGIN || b.y() < WALL_MARGIN || b.y() > size - WALL_MARGIN) return false;
        if (Math.abs(b.x() - centre) < HIVE_KEEP_OUT_X && Math.abs(b.y() - centre) < HIVE_KEEP_OUT_Y) return false;
        if (OWN_HALF_ONLY && (alliance == Alliance.RED ? b.x() > centre : b.x() < centre)) return false;
        return true;
    }
}
