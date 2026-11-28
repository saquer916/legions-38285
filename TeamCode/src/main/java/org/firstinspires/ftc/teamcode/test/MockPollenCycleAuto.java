package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.PollenCycle;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldConstants;

import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.auto.LimelightPollenAuto.CAMERA_FORWARD;
import static org.firstinspires.ftc.teamcode.auto.LimelightPollenAuto.CAMERA_LEFT;
import static org.firstinspires.ftc.teamcode.auto.LimelightPollenAuto.MAX_BALL_DISTANCE;

// The cycle auto's drive path on the bare drivetrain: same PollenCycle logic as the four competition autos, with
// pretend POLLEN where the simulator puts them (mirrored for blue) and pretend shooting. A ball counts as seen only when
// the Limelight could see it (inside its field of view, 10-60 in ahead).
@Autonomous(name = "Mock Pollen Cycle", group = "Test")
public class MockPollenCycleAuto extends OpMode {
    public static double HALF_FOV = Math.toRadians(27);
    public static double MIN_SEEN = 10;
    public static double SPIN_UP = 1.0;            // s of pretend spin-up
    public static double SHOT_GAP = 0.5;           // s between pretend shots
    public static int PRELOAD = 1;

    private static final double[][] RED_BALLS = {{30, 20}, {36, 20}, {42, 20}, {20, 60}, {24, 96}, {40, 110}, {54, 40},
            {32, 48}, {16, 30}, {44, 64}, {28, 120}, {50, 100}};

    private Follower follower;
    private List<LynxModule> hubs;
    private Alliance alliance = Alliance.RED;
    private boolean farCellUp = true;
    private PollenCycle cycle;
    private final List<Pose> balls = new ArrayList<>();
    private final ElapsedTime spinTimer = new ElapsedTime(), shotTimer = new ElapsedTime(), sinceShot = new ElapsedTime();
    private boolean spinning, feeding;
    private int held = PRELOAD;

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
        telemetry.addData("Needs", "about half a field clear on your side");
    }

    @Override
    public void start() {
        for (double[] b : RED_BALLS) {
            Pose p = new Pose(b[0], b[1]);
            balls.add(alliance == Alliance.RED ? p : FieldConstants.rotate180(p));
        }
        cycle = new PollenCycle(new MockIo(), alliance, farCellUp);
        cycle.start();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        follower.update();
        cycle.loop();
        if (feeding && held > 0 && shotTimer.seconds() > SHOT_GAP) {
            held--;
            shotTimer.reset();
            sinceShot.reset();
        }
        telemetry.addData("Step", cycle.step());
        telemetry.addData("Time", "%.1f", cycle.matchTime());
        telemetry.addData("Pose", follower.pose());
        telemetry.addData("Cycle", cycle.summary());
        telemetry.addData("Pretend balls left / held", "%d / %d", balls.size(), held);
    }

    private class MockIo implements PollenCycle.Io {
        @Override public Follower follower() { return follower; }

        @Override
        public void setSpinning(boolean on) {
            if (on && !spinning) spinTimer.reset();
            spinning = on;
        }

        @Override public void aim(boolean on) { }
        @Override public boolean shooterReady() { return spinning && spinTimer.seconds() > SPIN_UP; }

        @Override
        public void feed() {
            if (!feeding) { feeding = true; shotTimer.reset(); sinceShot.reset(); }
        }

        @Override public double secondsSinceShot() { return sinceShot.seconds(); }
        @Override public void stopFeeding() { feeding = false; }
        @Override public void intake(boolean on) { }

        @Override
        public List<Pose> visibleBalls(Pose pose) {
            double cos = Math.cos(pose.heading()), sin = Math.sin(pose.heading());
            double camX = pose.x() + CAMERA_FORWARD * cos - CAMERA_LEFT * sin, camY = pose.y() + CAMERA_FORWARD * sin + CAMERA_LEFT * cos;
            List<Pose> out = new ArrayList<>();
            for (Pose b : balls) {
                double dx = b.x() - camX, dy = b.y() - camY;
                double forward = dx * cos + dy * sin, left = -dx * sin + dy * cos;
                if (forward >= MIN_SEEN && forward <= MAX_BALL_DISTANCE && Math.abs(Math.atan2(left, forward)) <= HALF_FOV) out.add(b);
            }
            return out;
        }

        @Override
        public void pickedUp(Pose ball) {
            if (balls.remove(ball)) held++;
        }
    }
}
