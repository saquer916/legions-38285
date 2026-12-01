package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldConstants;

import java.util.List;

// The cycle auto: drive to the shooting spot for this HIVE tilt and shoot the preload, then repeat: look toward each
// end of the field, pick the end with more POLLEN, collect up to BALLS_PER_TRIP there, drive back to the spot and
// shoot. Robot hardware sits behind Io, so the same logic runs the real autos and the bare-drivetrain mock.
public class PollenCycle {
    public interface Io {
        Follower follower();
        void setSpinning(boolean on);
        void aim(boolean on);                // turret follows the CELL; off = parked at 0
        boolean shooterReady();
        void feed();                         // every loop while shooting
        double secondsSinceShot();
        void stopFeeding();
        void intake(boolean on);             // intake + transfer staging
        List<Pose> visibleBalls(Pose robot); // POLLEN the camera sees now, as field positions
        default void pickedUp(Pose ball) {}
    }

    // Red shooting spots (field inches) from the simulator's shot map for the 78 deg hood: the widest scoring speed
    // window for each raised CELL. Blue uses the 180 deg rotation.
    public static double FAR_UP_X = 22, FAR_UP_Y = 62;
    public static double AUDIENCE_UP_X = 22, AUDIENCE_UP_Y = 82;
    // Red look headings (deg). Straight ahead from the spots is the HIVE, where balls are off-limits, so the robot looks
    // toward each end of the field instead; the nearer end first, and a tie goes to it. In the simulator this scored
    // 17 vs 10 (far CELL up) and 21 vs 19 (audience CELL up) over 3 runs against looking ahead + one side.
    public static double FAR_UP_FIRST_LOOK_DEG = -90, FAR_UP_SECOND_LOOK_DEG = 90;
    public static double AUDIENCE_UP_FIRST_LOOK_DEG = 90, AUDIENCE_UP_SECOND_LOOK_DEG = -90;

    // Out of the start corner before turning (red frame, relative to the start pose): forward and to the right, in.
    public static double CORNER_OUT_FORWARD = 14, CORNER_OUT_RIGHT = 12.5;
    public static double SPOT_TOLERANCE = 1.5;          // in
    public static double DRIVE_TIMEOUT = 4.0;           // s per drive to or from the spot
    public static double SPIN_UP_TIMEOUT = 5.0;         // the yaw servo needs ~4 s for a 130 deg swing
    public static double EMPTY_TIME = 2.0;              // feeding ends once no ball has gone through for this long
    public static double FEED_TIME = 6.0;
    public static double LOOK_DWELL = 0.7;              // s at each look heading; the most balls seen in that time counts
    public static int BALLS_PER_TRIP = 3;
    public static double PICKUP_TIMEOUT = 3.5;
    public static double REFINE_DISTANCE = 18;          // re-aim at the ball while farther than this
    public static double SAME_BALL_RADIUS = 8;
    public static double LAST_PICKUP_TIME = 21;
    public static double STOP_TIME = 28;
    // field limits for a ball worth chasing
    public static double WALL_MARGIN = 8;
    public static double HIVE_KEEP_OUT_X = 36, HIVE_KEEP_OUT_Y = 31;

    public enum Step { LEAVE_CORNER, TO_SPOT, AIM, FEED, LOOK_FIRST, LOOK_SECOND, FIND, COLLECT, RETURN, DONE }

    private final Io io;
    private final Alliance alliance;
    private final Pose spot, cornerOut;
    private final double front, side;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private Step step = Step.TO_SPOT;
    private int frontCount, sideCount, tripCount, pickups, shootStops;
    private double chosen;
    private boolean turnedBack;
    private Pose ball, approach;

    public PollenCycle(Io io, Alliance alliance, boolean farCellUp) {
        this.io = io;
        this.alliance = alliance;
        boolean red = alliance == Alliance.RED;
        double sx = farCellUp ? FAR_UP_X : AUDIENCE_UP_X, sy = farCellUp ? FAR_UP_Y : AUDIENCE_UP_Y;
        double f = Math.toRadians(farCellUp ? FAR_UP_FIRST_LOOK_DEG : AUDIENCE_UP_FIRST_LOOK_DEG);
        double s = Math.toRadians(farCellUp ? FAR_UP_SECOND_LOOK_DEG : AUDIENCE_UP_SECOND_LOOK_DEG);
        // Shoot facing away from the CELL so the turret only needs a small correction from centre.
        Pose cell = FieldConstants.raisedCell(Alliance.RED, farCellUp);
        double shootHeading = Math.atan2(cell.y() - sy, cell.x() - sx) - Shooter.TURRET_ZERO_HEADING;
        Pose redSpot = new Pose(sx, sy, shootHeading);
        Pose redStart = FieldConstants.startPose(Alliance.RED);
        Pose redOut = new Pose(redStart.x() + CORNER_OUT_FORWARD, redStart.y() - CORNER_OUT_RIGHT, redStart.heading());
        spot = red ? redSpot : FieldConstants.rotate180(redSpot);
        cornerOut = red ? redOut : FieldConstants.rotate180(redOut);
        front = red ? f : f + Math.PI;
        side = red ? s : s + Math.PI;
    }

    public void start() {
        Pose start = FieldConstants.startPose(alliance);
        io.follower().setPose(start);
        matchTimer.reset();
        io.setSpinning(true);
        io.aim(false);
        io.follower().hold(cornerOut);      // straight out of the corner first: turning there would hit the walls
        next(Step.LEAVE_CORNER);
    }

    public void loop() {
        Pose pose = io.follower().pose();
        if (step != Step.DONE && matchTimer.seconds() > STOP_TIME) {
            stopAll();
            io.follower().hold(pose);
            step = Step.DONE;
        }
        switch (step) {
            case LEAVE_CORNER:
                if (pose.distance(cornerOut) < 2 * SPOT_TOLERANCE || timer.seconds() > DRIVE_TIMEOUT) {
                    io.follower().hold(spot);
                    next(Step.TO_SPOT);
                }
                break;
            case TO_SPOT:
            case RETURN:
                if ((pose.distance(spot) < SPOT_TOLERANCE && Math.abs(headingError(pose, spot.heading())) < Math.toRadians(4)) || timer.seconds() > DRIVE_TIMEOUT) {
                    io.intake(false);
                    io.aim(true);
                    next(Step.AIM);
                }
                break;
            case AIM:
                if (io.shooterReady() || timer.seconds() > SPIN_UP_TIMEOUT) next(Step.FEED);
                break;
            case FEED:
                io.feed();
                if (timer.seconds() > 0.3 && (io.secondsSinceShot() > EMPTY_TIME || timer.seconds() > FEED_TIME)) {
                    io.stopFeeding();
                    io.setSpinning(false);
                    io.aim(false);
                    shootStops++;
                    if (matchTimer.seconds() > LAST_PICKUP_TIME) {
                        io.follower().hold(spot);
                        next(Step.DONE);
                    } else {
                        frontCount = sideCount = 0;
                        io.follower().hold(spot.withHeading(front));
                        next(Step.LOOK_FIRST);
                    }
                }
                break;
            case LOOK_FIRST:
                frontCount = Math.max(frontCount, countVisible(pose));
                if (timer.seconds() > LOOK_DWELL) {
                    io.follower().hold(spot.withHeading(side));
                    next(Step.LOOK_SECOND);
                }
                break;
            case LOOK_SECOND:
                if (Math.abs(headingError(pose, side)) < Math.toRadians(6)) sideCount = Math.max(sideCount, countVisible(pose));
                if (timer.seconds() > LOOK_DWELL + 0.6) {
                    if (frontCount == 0 && sideCount == 0) {
                        io.follower().hold(spot);           // nothing to chase: wait at the spot
                        next(Step.DONE);
                    } else {
                        chosen = sideCount > frontCount ? side : front;
                        io.follower().hold(spot.withHeading(chosen));
                        tripCount = 0;
                        turnedBack = false;
                        next(Step.FIND);
                    }
                }
                break;
            case FIND: {
                Pose found = timer.seconds() > 0.25 ? nearest(pose) : null;
                if (found != null) {
                    driveTo(found, pose);
                    io.intake(true);
                    next(Step.COLLECT);
                } else if (timer.seconds() > LOOK_DWELL) {
                    if (!turnedBack) {
                        // nothing in view from here: face the chosen side once more before giving up on this trip
                        turnedBack = true;
                        io.follower().hold(pose.withHeading(chosen));
                        timer.reset();
                    } else {
                        goBack();
                    }
                }
                break;
            }
            case COLLECT:
                if (pose.distance(ball) > REFINE_DISTANCE) {
                    Pose seen = nearest(pose);
                    if (seen != null && seen.distance(ball) < SAME_BALL_RADIUS) driveTo(seen, pose);
                }
                if (pose.distance(approach) < LimelightPollenAuto.ARRIVE_TOLERANCE || timer.seconds() > PICKUP_TIMEOUT) {
                    io.pickedUp(ball);
                    pickups++;
                    tripCount++;
                    if (tripCount >= BALLS_PER_TRIP || matchTimer.seconds() > LAST_PICKUP_TIME) {
                        goBack();
                    } else {
                        turnedBack = false;
                        io.follower().hold(pose);
                        next(Step.FIND);
                    }
                }
                break;
            default:
                break;
        }
    }

    private void goBack() {
        io.setSpinning(true);                // spin up on the way back
        io.follower().hold(spot);
        next(Step.RETURN);
    }

    private void stopAll() {
        io.aim(false);
        io.stopFeeding();
        io.intake(false);
        io.setSpinning(false);
    }

    private void next(Step s) {
        step = s;
        timer.reset();
    }

    private static double headingError(Pose pose, double heading) {
        return AngleUnit.normalizeRadians(heading - pose.heading());
    }

    private int countVisible(Pose pose) {
        int n = 0;
        for (Pose b : io.visibleBalls(pose)) if (worthChasing(b)) n++;
        return n;
    }

    private Pose nearest(Pose pose) {
        Pose best = null;
        double bestDistance = Double.MAX_VALUE;
        for (Pose b : io.visibleBalls(pose)) {
            if (!worthChasing(b)) continue;
            double d = pose.distance(b);
            if (d < bestDistance) {
                bestDistance = d;
                best = b;
            }
        }
        return best;
    }

    // Drive so the roller passes OVERDRIVE inches beyond the ball, facing it.
    private void driveTo(Pose target, Pose pose) {
        ball = target;
        double heading = Math.atan2(target.y() - pose.y(), target.x() - pose.x());
        double back = LimelightPollenAuto.INTAKE_REACH - LimelightPollenAuto.OVERDRIVE;
        approach = new Pose(target.x() - back * Math.cos(heading), target.y() - back * Math.sin(heading), heading);
        io.follower().hold(approach);
    }

    // Inside the walls, clear of the HIVE, on our half.
    private boolean worthChasing(Pose b) {
        double size = FieldConstants.FIELD_SIZE, centre = size / 2;
        if (b.x() < WALL_MARGIN || b.x() > size - WALL_MARGIN || b.y() < WALL_MARGIN || b.y() > size - WALL_MARGIN) return false;
        if (Math.abs(b.x() - centre) < HIVE_KEEP_OUT_X && Math.abs(b.y() - centre) < HIVE_KEEP_OUT_Y) return false;
        return alliance == Alliance.RED ? b.x() <= centre : b.x() >= centre;
    }

    public Step step() {
        return step;
    }

    public String summary() {
        return String.format("shooting stops %d, picked up %d, last look: first %d / second %d", shootStops, pickups, frontCount, sideCount);
    }

    public Pose spot() {
        return spot;
    }

    public double matchTime() {
        return matchTimer.seconds();
    }
}
