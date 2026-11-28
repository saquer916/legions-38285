package org.firstinspires.ftc.teamcode.test;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

// Drivetrain-only path check: needs just the four drive motors and the Pinpoint, so it runs on the bare drivetrain.
// Start with the robot square on the tiles and SIDE inches of clear floor ahead and to its left. It drives forward,
// strafes left, turns 90 deg, then drives and turns back to the start, stopping at each corner, and reports how close
// it got. Pose is relative to where it starts.
@Autonomous(name = "Drive Test", group = "Test")
public class DriveTestAuto extends OpMode {
    public static double SIDE = 24;                          // in
    public static double POSITION_TOLERANCE = 1.0;           // in
    public static double HEADING_TOLERANCE_DEG = 2.0;
    public static double LEG_TIMEOUT = 4.0;                  // s, then it moves on and reports the miss
    public static double PAUSE = 0.75;                       // s at each corner

    private static final String[] LEGS = {"forward", "strafe left", "turn left 90", "back to start"};

    private Follower follower;
    private List<LynxModule> hubs;
    private Pose[] targets;
    private final String[] results = new String[LEGS.length];
    private final ElapsedTime timer = new ElapsedTime();
    private int leg = 0;
    private boolean arrived = false;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        follower = Constants.create(hardwareMap);
        Pose start = new Pose(24, 24, 0);
        targets = new Pose[]{
                new Pose(24 + SIDE, 24, 0),
                new Pose(24 + SIDE, 24 + SIDE, 0),
                new Pose(24 + SIDE, 24 + SIDE, Math.PI / 2),
                start,
        };
        follower.setPose(start);
        telemetry.addData("Drive Test", "Square the robot on the tiles with %.0f in clear ahead and to the left", SIDE);
    }

    @Override
    public void start() {
        follower.hold(targets[0]);
        timer.reset();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        follower.update();

        Pose pose = follower.pose();
        if (leg < targets.length) {
            Pose target = targets[leg];
            double error = pose.distance(target);
            double headingError = Math.toDegrees(AngleUnit.normalizeRadians(target.heading() - pose.heading()));
            if (!arrived && ((error < POSITION_TOLERANCE && Math.abs(headingError) < HEADING_TOLERANCE_DEG) || timer.seconds() > LEG_TIMEOUT)) {
                boolean made = timer.seconds() <= LEG_TIMEOUT;
                results[leg] = String.format("%s in %.1f s, off by %.1f in / %.1f deg", made ? "reached" : "TIMED OUT", timer.seconds(), error, headingError);
                arrived = true;
                timer.reset();
            } else if (arrived && timer.seconds() > PAUSE) {
                leg++;
                arrived = false;
                timer.reset();
                if (leg < targets.length) follower.hold(targets[leg]);
            }
            if (leg < targets.length) {
                telemetry.addData("Leg", "%d of %d: %s", leg + 1, targets.length, LEGS[leg]);
                telemetry.addData("Target", targets[leg]);
                telemetry.addData("Error", "%.1f in, %.1f deg", error, headingError);
            }
        } else {
            telemetry.addData("Leg", "done");
        }
        telemetry.addData("Pose", pose);
        for (int i = 0; i < LEGS.length; i++) telemetry.addData(LEGS[i], results[i] == null ? "-" : results[i]);
    }
}
