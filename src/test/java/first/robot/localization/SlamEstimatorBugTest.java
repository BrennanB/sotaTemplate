package first.robot.localization;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.MathUtil;

/** Demonstrations of bugs found in review. Each test fails on the current code. */
class SlamEstimatorBugTest {
  private static final double DT = 0.02;
  private static final double FOV = Math.toRadians(35.0);

  private static final CameraModel[] CAMERAS = {
    new CameraModel(
        "front",
        new Transform3d(0.3, 0.0, 0.5, new Rotation3d(0.0, 0.0, 0.0)),
        Math.toRadians(0.4),
        0.02,
        0.01,
        7.0,
        0.001),
    new CameraModel(
        "back",
        new Transform3d(-0.3, 0.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI)),
        Math.toRadians(0.4),
        0.02,
        0.01,
        7.0,
        0.001),
  };

  private static Map<Integer, Pose3d> layout() {
    Map<Integer, Pose3d> tags = new HashMap<>();
    for (var tag : Field.loadField(Fields.FRC_2026_REBUILT_WELDED).getTags()) {
      tags.put(tag.getID(), tag.getPose());
    }
    return tags;
  }

  private static Pose2d truePose(double t) {
    double w = 2.0 * Math.PI / 12.0;
    return new Pose2d(
        8.27 + 3.0 * Math.cos(w * t),
        4.03 + 2.2 * Math.sin(w * t),
        new Rotation2d(0.6 * Math.sin(0.4 * t)));
  }

  private static TagObservation observe(
      Pose2d robot, int cameraIndex, int tagId, Pose3d tag, double t, Random rng) {
    CameraModel cam = CAMERAS[cameraIndex];
    Pose2d camPose =
        robot.transformBy(
            new Transform2d(
                cam.robotToCamera().getX(),
                cam.robotToCamera().getY(),
                new Rotation2d(cam.robotToCamera().getRotation().getZ())));
    Translation2d toTag = tag.toPose2d().getTranslation().minus(camPose.getTranslation());
    double range = toTag.getNorm();
    if (range > cam.maxRangeMeters() || range < 0.3) return null;
    Rotation2d tagFacing = tag.toPose2d().getRotation();
    double facingDot =
        -(toTag.getX() * tagFacing.getCos() + toTag.getY() * tagFacing.getSin()) / range;
    if (facingDot < 0.25) return null;
    double bearing =
        MathUtil.angleModulus(
            Math.atan2(toTag.getY(), toTag.getX()) - camPose.getRotation().getRadians());
    if (Math.abs(bearing) > FOV) return null;
    double h = new SlamConfig().tagSizeMeters / 2.0;
    double[][] signs = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    Pose3d camera3d = new Pose3d(robot).transformBy(cam.robotToCamera());
    double[] corners = new double[8];
    for (int k = 0; k < 4; k++) {
      Translation3d world =
          tag.transformBy(new Transform3d(0.0, signs[k][0] * h, signs[k][1] * h, Rotation3d.ZERO))
              .getTranslation();
      Translation3d p = new Pose3d(world, Rotation3d.ZERO).relativeTo(camera3d).getTranslation();
      corners[2 * k] = -p.getY() / p.getX() + rng.nextGaussian() * cam.cornerStdDev();
      corners[2 * k + 1] = p.getZ() / p.getX() + rng.nextGaussian() * cam.cornerStdDev();
    }
    return new TagObservation(
        t,
        cameraIndex,
        tagId,
        bearing + rng.nextGaussian() * cam.bearingStdDevRad(),
        range + rng.nextGaussian() * 0.02,
        1.0,
        corners);
  }

  private static List<TagObservation> frame(
      Pose2d truth, Map<Integer, Pose3d> tags, double t, double stamp, Random rng) {
    List<TagObservation> out = new ArrayList<>();
    for (int c = 0; c < CAMERAS.length; c++) {
      for (var e : tags.entrySet()) {
        var obs = observe(truth, c, e.getKey(), e.getValue(), stamp, rng);
        if (obs != null) out.add(obs);
      }
    }
    return out;
  }

  /**
   * Drives the lap with a perfect gyro (offset 0) and odometry frame equal to the field, so the
   * only thing wrong is the pose passed to resetPose.
   */
  private static SlamEstimator lapAfterReset(Pose2d resetTo, double duration) {
    SlamEstimator slam = new SlamEstimator(new SlamConfig(), CAMERAS, layout());
    Random rng = new Random(7);
    Map<Integer, Pose3d> tags = layout();
    for (int step = 0; step <= (int) (duration / DT); step++) {
      double t = step * DT;
      Pose2d truth = truePose(t);
      slam.addOdometry(t, truth, truth.getRotation().getRadians(), true);
      if (step == 0) slam.resetPose(resetTo);
      if (step % 2 == 0) slam.addObservations(frame(truth, tags, t, t, rng));
      slam.update();
      if (step % 250 == 0) {
        System.out.printf(
            "  t=%.0f error %.3f m%n",
            t, slam.getEstimatedPose().getTranslation().getDistance(truth.getTranslation()));
      }
    }
    return slam;
  }

  /**
   * An auto started from the wrong spot resets with a tight σ (resetStdDevMeters). The first solves
   * split the difference between that anchor and the tags, and marginalization folds the tags'
   * pulled positions into the map as if the robot pose were known to windowPriorStdDevMeters. The
   * pose recovers within a few seconds, but the map keeps the damage: the next time the robot sees
   * those tags it is pulled off again, and saveMap writes the corrupted map to disk.
   */
  @Test
  void wrongResetPoseCorruptsMap() {
    Pose2d truth0 = truePose(0.0);
    Pose2d wrong = new Pose2d(truth0.getX() - 2.0, truth0.getY(), truth0.getRotation());
    SlamEstimator slam = lapAfterReset(wrong, 60.0);
    double err =
        slam.getEstimatedPose().getTranslation().getDistance(truePose(60.0).getTranslation());
    double worstTag = 0.0;
    for (double c : slam.getTagCorrections().values()) worstTag = Math.max(worstTag, c);
    double worstSaved = 0.0;
    var layout = layout();
    for (var tag : slam.exportLearnedMap()) {
      var truth = layout.get(tag.id()).getTranslation().toTranslation2d();
      worstSaved = Math.max(worstSaved, Math.hypot(tag.x() - truth.getX(), tag.y() - truth.getY()));
    }
    System.out.printf(
        "reset 2 m off, 60 s of tags on a perfect field: pose error %.3f m, worst tag %.3f m,"
            + " worst saved tag %.3f m%n",
        err, worstTag, worstSaved);
    assertTrue(worstSaved < 0.05, "saved map corrupted by " + worstSaved);
    assertTrue(err < 0.05, "pose error " + err);
  }

  /**
   * Camera timestamps a bit ahead of odometry (clock skew, or an odometry batch that lags): each
   * observation is clamped to the latest odometry time but never merged with the keyframe already
   * there, so every tag in every frame gets its own duplicate keyframe and the window churns.
   */
  @Test
  void futureObservationsDuplicateKeyframes() {
    SlamEstimator slam = new SlamEstimator(new SlamConfig(), CAMERAS, layout());
    Random rng = new Random(3);
    Pose2d truth = truePose(0.0);
    double yaw = truth.getRotation().getRadians();
    slam.addOdometry(0.0, truth, yaw, true);
    slam.resetPose(truth);
    for (int step = 1; step <= 20; step++) {
      double t = step * DT;
      slam.addOdometry(t, truth, yaw, true);
      // Stamped 30 ms after the newest odometry sample
      slam.addObservations(frame(truth, layout(), t, t + 0.03, rng));
      slam.update();
    }
    int keyframes = slam.getKeyframePoses().length;
    System.out.printf("stationary 0.4 s with future-stamped frames: %d keyframes%n", keyframes);
    // Stationary for 0.4 s: no motion/turn/stale trigger, so one keyframe per frame at most (21)
    assertTrue(keyframes <= 21, "keyframes " + keyframes);
  }

  /**
   * A tag moved further than movedTagPriorSigma × the released layout σ (3 × 0.3 m) keeps failing
   * the prior-disagreement check after it is forgotten, because forgetTag zeroes learnedInfo so the
   * "prior" it is compared against is still the old layout position. It is re-forgotten every
   * movedTagMisfitSolves solves, so its learned info never accumulates.
   */
  @Test
  void farMovedTagIsForgottenOverAndOver() {
    // Find the tag seen most on this lap
    SlamEstimator probe = lapAfterReset(truePose(0.0), 12.0);
    int id = -1;
    double best = Double.POSITIVE_INFINITY;
    for (var e : probe.getTagStdDevs().entrySet()) {
      if (e.getValue() < best) {
        best = e.getValue();
        id = e.getKey();
      }
    }
    Map<Integer, Pose3d> field = layout();
    Pose3d moved = field.get(id).transformBy(new Transform3d(0.0, 1.0, 0.0, Rotation3d.ZERO));
    field.put(id, moved);

    SlamEstimator slam = new SlamEstimator(new SlamConfig(), CAMERAS, layout());
    Random rng = new Random(7);
    for (int step = 0; step <= (int) (40.0 / DT); step++) {
      double t = step * DT;
      Pose2d truth = truePose(t);
      slam.addOdometry(t, truth, truth.getRotation().getRadians(), true);
      if (step == 0) slam.resetPose(truth);
      if (step % 2 == 0) slam.addObservations(frame(truth, field, t, t, rng));
      slam.update();
    }
    double tagErr =
        slam.getTagEstimates()
            .get(id)
            .getTranslation()
            .toTranslation2d()
            .getDistance(moved.getTranslation().toTranslation2d());
    double saved = 0.0;
    for (var tag : slam.exportLearnedMap()) if (tag.id() == id) saved = tag.positionInfo();
    System.out.printf(
        "tag %d moved 1.0 m: moved-tag events %d, tag error %.3f m, std %.3f m, saved info %.1f%n",
        id, slam.getMovedTagEvents(), tagErr, slam.getTagStdDevs().get(id), saved);
    assertTrue(slam.getMovedTagEvents() <= 3, "events " + slam.getMovedTagEvents());
  }

  /**
   * resetPose before the first odometry sample builds its keyframe from Pose2d.ZERO, so the first
   * real sample is taken as a jump from the origin to wherever the odometry frame happens to be.
   */
  @Test
  void resetBeforeFirstOdometryJumps() {
    SlamEstimator slam = new SlamEstimator(new SlamConfig(), CAMERAS, layout());
    Pose2d start = new Pose2d(5.0, 5.0, Rotation2d.ZERO);
    slam.resetPose(start);
    Pose2d odom = new Pose2d(1.0, 1.0, Rotation2d.ZERO);
    for (int step = 0; step < 50; step++) {
      slam.addOdometry(step * DT, odom, 0.0, true);
      slam.update();
    }
    Pose2d est = slam.getEstimatedPose();
    System.out.printf("reset before odometry, robot never moved: estimate %s%n", est);
    assertEquals(0.0, est.getTranslation().getDistance(start.getTranslation()), 1e-6);
  }

  @Test
  void rigidFitRecoversHeadingAndPosition() {
    double theta = 1.7;
    double x = 3.0;
    double y = -2.0;
    List<double[]> pq = new ArrayList<>();
    for (double[] p : new double[][] {{2, 1}, {4, -1}, {1, -3}}) {
      double qx = x + Math.cos(theta) * p[0] - Math.sin(theta) * p[1];
      double qy = y + Math.sin(theta) * p[0] + Math.cos(theta) * p[1];
      pq.add(new double[] {p[0], p[1], qx, qy});
    }
    double[] fit = SlamEstimator.rigidFit(pq);
    assertEquals(x, fit[0], 1e-9);
    assertEquals(y, fit[1], 1e-9);
    assertEquals(theta, fit[2], 1e-9);
    assertNull(SlamEstimator.rigidFit(List.of(pq.get(0))));
  }
}
