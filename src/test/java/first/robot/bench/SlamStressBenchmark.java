package first.robot.bench;

import first.robot.localization.CameraModel;
import first.robot.localization.SlamConfig;
import first.robot.localization.SlamEstimator;
import first.robot.localization.TagObservation;
import first.robot.subsystems.vision.TagQC;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIO.RawFiducial;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Transform3d;

/**
 * The main benchmark simulates the world with exactly the model the SLAM assumes. This one breaks
 * one assumption at a time (camera mount, timestamps, gyro drift, start pose) and reports error and
 * whether the published std dev still covers it. Run with {@code ./gradlew benchmark --tests
 * '*SlamStress*'}.
 */
@Tag("benchmark")
public class SlamStressBenchmark {
  private static final Map<Integer, Pose3d> LAYOUT = VisionConstants.TAG_POSES;
  private static final CameraModel[] NOMINAL = VisionConstants.CAMERAS;
  private static final long[] SEEDS = {4476, 101, 202};
  private static final double WARMUP = 3.0;

  private record Case(
      String name,
      CameraModel[] trueCameras,
      double timestampBiasSecs,
      double gyroDriftRadPerSec,
      Transform2d startError,
      double tiltRadPerMps2,
      boolean imuTilt) {
    Case(String name, CameraModel[] trueCameras) {
      this(name, trueCameras, 0, 0, Transform2d.ZERO);
    }

    Case(
        String name,
        CameraModel[] trueCameras,
        double timestampBiasSecs,
        double gyroDriftRadPerSec,
        Transform2d startError) {
      this(name, trueCameras, timestampBiasSecs, gyroDriftRadPerSec, startError, 0.0, false);
    }
  }

  /** The tags more than 8 m from the robot's true position at time t. */
  private static Map<Integer, Pose3d> farTagsOnly(double t) {
    var robot = SyntheticMatch.truePose(t).getTranslation();
    Map<Integer, Pose3d> far = new java.util.LinkedHashMap<>();
    LAYOUT.forEach(
        (id, pose) -> {
          if (pose.getTranslation().toTranslation2d().getDistance(robot) > 8.0) far.put(id, pose);
        });
    return far;
  }

  /** Every camera's true mount is off by {@code err}, applied in the camera's own frame. */
  private static CameraModel[] mountError(Transform3d err, boolean frontOnly) {
    CameraModel[] out = NOMINAL.clone();
    for (int c = 0; c < out.length; c++) {
      if (frontOnly && c > 0) continue;
      var m = out[c];
      out[c] =
          new CameraModel(
              m.name(),
              m.robotToCamera().plus(err),
              m.bearingStdDevRad(),
              m.rangeStdDevBaseMeters(),
              m.rangeStdDevPerMeterSq(),
              m.maxRangeMeters(),
              m.cornerStdDev());
    }
    return out;
  }

  private static Transform3d rot(double rollDeg, double pitchDeg, double yawDeg) {
    return new Transform3d(
        0,
        0,
        0,
        new Rotation3d(Math.toRadians(rollDeg), Math.toRadians(pitchDeg), Math.toRadians(yawDeg)));
  }

  private static List<Case> cases() {
    double deg = Math.PI / 180;
    return List.of(
        new Case("Clean (same as main benchmark)", NOMINAL),
        new Case("Single noisy camera (3 px)", new CameraModel[] {NOMINAL[0]}),
        new Case("Far tags only (same as main benchmark)", NOMINAL),
        new Case("Both cams pitch +0.5°", mountError(rot(0, 0.5, 0), false)),
        new Case("Both cams pitch +1°", mountError(rot(0, 1, 0), false)),
        new Case("Front cam yaw +1°", mountError(rot(0, 0, 1), true)),
        new Case("Front cam roll +2°", mountError(rot(2, 0, 0), true)),
        new Case(
            "Front cam 2 cm off (x,y,z)",
            mountError(new Transform3d(0.02, 0.02, 0.02, Rotation3d.ZERO), true)),
        new Case("Timestamps 10 ms late", NOMINAL, 0.010, 0, Transform2d.ZERO),
        new Case("Timestamps 30 ms late", NOMINAL, 0.030, 0, Transform2d.ZERO),
        new Case("Gyro drift 1°/min", NOMINAL, 0, deg / 60, Transform2d.ZERO),
        new Case("Gyro drift 5°/min", NOMINAL, 0, 5 * deg / 60, Transform2d.ZERO),
        new Case(
            "Start pose 0.5 m, 10° off",
            NOMINAL,
            0,
            0,
            new Transform2d(0.4, 0.3, Rotation2d.fromDegrees(10))),
        new Case(
            "Start pose 2 m, 90° off",
            NOMINAL,
            0,
            0,
            new Transform2d(1.5, -1.3, Rotation2d.fromDegrees(90))),
        new Case(
            "Realistic combo",
            mountError(
                new Transform3d(0.01, -0.01, 0.01, new Rotation3d(0.5 * deg, 0.5 * deg, 0.5 * deg)),
                false),
            0.005,
            deg / 60,
            new Transform2d(0.1, 0.1, Rotation2d.fromDegrees(3))),
        // This path peaks near 1.3 m/s²; a real swerve accelerates several times harder
        new Case("Chassis tilt 0.5°/(m/s²)", NOMINAL, 0, 0, Transform2d.ZERO, 0.5 * deg, false),
        new Case("Chassis tilt 1.5°/(m/s²)", NOMINAL, 0, 0, Transform2d.ZERO, 1.5 * deg, false),
        new Case(
            "Tilt 0.5°/(m/s²), IMU roll/pitch", NOMINAL, 0, 0, Transform2d.ZERO, 0.5 * deg, true),
        new Case(
            "Tilt 1.5°/(m/s²), IMU roll/pitch", NOMINAL, 0, 0, Transform2d.ZERO, 1.5 * deg, true),
        new Case("Tilt 1.5°/(m/s²), perfect IMU", NOMINAL, 0, 0, Transform2d.ZERO, 1.5 * deg, true),
        new Case(
            "Combo + tilt 1.5°/(m/s²), IMU",
            mountError(
                new Transform3d(0.01, -0.01, 0.01, new Rotation3d(0.5 * deg, 0.5 * deg, 0.5 * deg)),
                false),
            0.005,
            deg / 60,
            new Transform2d(0.1, 0.1, Rotation2d.fromDegrees(3)),
            1.5 * deg,
            true));
  }

  private static SyntheticMatch.Params params(
      CameraModel[] trueCameras, long seed, double tilt, boolean farOnly) {
    return new SyntheticMatch.Params(
        60.0,
        farOnly ? SlamStressBenchmark::farTagsOnly : t -> LAYOUT,
        trueCameras,
        trueCameras.length == 1 ? 3.0 : 1.0,
        1.03,
        0.35,
        30.0,
        0.035,
        Math.toRadians(80.0),
        Math.toRadians(56.0),
        VisionConstants.TAG_SIZE_METERS,
        1000.0,
        seed,
        tilt);
  }

  /** Adds a gyro drift to every sample and re-integrates odometry on the drifted heading. */
  private static List<SyntheticMatch.Step> withGyroDrift(
      List<SyntheticMatch.Step> steps, double rate) {
    if (rate == 0) return steps;
    List<SyntheticMatch.Step> out = new ArrayList<>();
    Pose2d prevOrig = null;
    Pose2d prevNew = null;
    for (var step : steps) {
      List<SyntheticMatch.OdometrySample> samples = new ArrayList<>();
      for (var s : step.odometrySamples()) {
        double yaw = s.gyroYaw() + rate * s.t();
        Pose2d next;
        if (prevOrig == null) {
          next = new Pose2d(s.odometry().getTranslation(), new Rotation2d(yaw));
        } else {
          var moved =
              s.odometry()
                  .getTranslation()
                  .minus(prevOrig.getTranslation())
                  .rotateBy(prevOrig.getRotation().unaryMinus());
          next =
              new Pose2d(
                  prevNew.getTranslation().plus(moved.rotateBy(prevNew.getRotation())),
                  new Rotation2d(yaw));
        }
        prevOrig = s.odometry();
        prevNew = next;
        samples.add(new SyntheticMatch.OdometrySample(s.t(), next, yaw));
      }
      out.add(new SyntheticMatch.Step(step.t(), step.truth(), samples, step.delivered()));
    }
    return out;
  }

  private static RawFiducial shiftTime(RawFiducial f, double bias) {
    return new RawFiducial(
        f.timestamp() + bias,
        f.id(),
        f.txRad(),
        f.tyRad(),
        f.distanceMeters(),
        f.ambiguity(),
        f.c0x(),
        f.c0y(),
        f.c1x(),
        f.c1y(),
        f.c2x(),
        f.c2y(),
        f.c3x(),
        f.c3y());
  }

  /** [rms cm, p95 cm, max cm, heading rms deg, 2σ coverage %, median err/σ, final err cm]. */
  private static double[] run(Case c, long seed, boolean calibrate) {
    var steps =
        withGyroDrift(
            SyntheticMatch.generate(
                params(c.trueCameras(), seed, c.tiltRadPerMps2(), c.name().startsWith("Far"))),
            c.gyroDriftRadPerSec());
    var config = new SlamConfig();
    config.calibrateMounts = calibrate;
    String mountStep = System.getProperty("stress.mountStepDeg", "");
    if (!mountStep.isEmpty()) {
      config.mountStepStdDevRad = Math.toRadians(Double.parseDouble(mountStep));
    }
    if (System.getProperty("stress.noReloc") != null) config.relocalizeRejections = 1 << 30;
    for (String kv : System.getProperty("stress.cfg", "").split(",")) {
      if (kv.isBlank()) continue;
      String[] p = kv.split("=");
      try {
        var f = SlamConfig.class.getField(p[0].trim());
        if (f.getType() == double.class) f.setDouble(config, Double.parseDouble(p[1]));
        else if (f.getType() == int.class) f.setInt(config, Integer.parseInt(p[1]));
        else f.setBoolean(config, Boolean.parseBoolean(p[1]));
      } catch (ReflectiveOperationException e) {
        throw new IllegalArgumentException(kv, e);
      }
    }
    if (System.getProperty("stress.anneal") != null) {
      config.mountAnnealSolves = Double.parseDouble(System.getProperty("stress.anneal"));
    }
    var cams = c.trueCameras().length == 1 ? new CameraModel[] {NOMINAL[0]} : NOMINAL;
    var slam = new SlamEstimator(config, cams, LAYOUT);
    var first0 = steps.get(0);
    var pv =
        new PhotonVisionBaseline(
            NOMINAL,
            LAYOUT,
            first0.truth().plus(c.startError()),
            first0.odometry(),
            first0.gyroYaw(),
            1000.0);
    double pvSq = 0;
    var imuRng = new java.util.Random(seed + 7);
    double lastBad = 0;
    List<Double> errors = new ArrayList<>();
    List<Double> headings = new ArrayList<>();
    List<Double> ratio = new ArrayList<>();
    boolean first = true;
    double maxMount = 0;
    for (var step : steps) {
      for (var s : step.odometrySamples()) {
        slam.addOdometry(s.t(), s.odometry(), s.gyroYaw(), true);
        if (c.imuTilt()) {
          // Assumed IMU: 0.2° bias per axis (the mount calibration absorbs it) and 0.05° noise
          double bias = c.name().contains("perfect") ? 0 : Math.toRadians(0.2);
          double noise = c.name().contains("perfect") ? 0 : Math.toRadians(0.05);
          var tilt = SyntheticMatch.tiltedPose(s.t(), c.tiltRadPerMps2()).getRotation();
          slam.addChassisTilt(
              s.t(),
              tilt.getX() + bias + imuRng.nextGaussian() * noise,
              tilt.getY() - bias + imuRng.nextGaussian() * noise);
        }
        pv.addOdometry(s.t(), s.odometry(), s.gyroYaw());
      }
      for (var frame : step.delivered()) {
        pv.addFrame(
            new SyntheticMatch.Frame(
                frame.captureTime() + c.timestampBiasSecs(),
                frame.camera(),
                frame.fiducials().stream().map(f -> shiftTime(f, c.timestampBiasSecs())).toList()));
        pv.takeRawPose();
      }
      if (first) {
        slam.resetPose(step.truth().plus(c.startError()));
        first = false;
      }
      List<TagObservation> observations = new ArrayList<>();
      for (var frame : step.delivered()) {
        var shifted =
            frame.fiducials().stream()
                .map(f -> shiftTime(f, c.timestampBiasSecs()))
                .toArray(RawFiducial[]::new);
        var qc =
            TagQC.check(
                shifted,
                LAYOUT.keySet(),
                VisionConstants.TAG_SIZE_METERS,
                VisionConstants.MAX_AMBIGUITY);
        for (var f : qc.accepted()) {
          observations.add(
              Vision.toObservation(
                  frame.camera(), cams[frame.camera()], f, LAYOUT.get(f.id()).getZ()));
        }
      }
      slam.addObservations(observations);
      slam.update();
      for (var m : slam.getMountCorrections()) {
        maxMount =
            Math.max(
                maxMount,
                Math.max(Math.abs(m.getX()), Math.max(Math.abs(m.getY()), Math.abs(m.getZ()))));
      }
      if (step.t() < WARMUP) continue;
      Pose2d est = slam.getEstimatedPose();
      double err = est.getTranslation().getDistance(step.truth().getTranslation());
      errors.add(err);
      if (err > 0.10) lastBad = step.t();
      pvSq += Math.pow(pv.getPose().getTranslation().getDistance(step.truth().getTranslation()), 2);
      headings.add(Math.abs(est.getRotation().minus(step.truth().getRotation()).getRadians()));
      ratio.add(err / Math.max(1e-6, slam.getPositionStdDevMeters()));
    }
    double[] e = errors.stream().mapToDouble(Double::doubleValue).sorted().toArray();
    double[] r = ratio.stream().mapToDouble(Double::doubleValue).sorted().toArray();
    double rms = Math.sqrt(Arrays.stream(e).map(x -> x * x).average().orElse(0));
    double hRms = Math.sqrt(headings.stream().mapToDouble(x -> x * x).average().orElse(0));
    double covered = Arrays.stream(r).filter(x -> x <= 2.0).count() / (double) r.length;
    return new double[] {
      rms * 100,
      e[(int) (0.95 * (e.length - 1))] * 100,
      e[e.length - 1] * 100,
      Math.toDegrees(hRms),
      covered * 100,
      r[r.length / 2],
      errors.get(errors.size() - 1) * 100,
      Math.sqrt(pvSq / errors.size()) * 100,
      lastBad,
      Math.toDegrees(maxMount),
      Arrays.stream(slam.getCameraNoiseScales()).max().orElse(1)
    };
  }

  @Test
  void stress() {
    var sb = new StringBuilder();
    sb.append(
        "| Case | RMS cm | p95 cm | max cm | heading RMS ° | err ≤ 2σ % | median err/σ | final cm"
            + " | PV RMS cm | last >10 cm (s) | max mount corr ° | noise scale | RMS no mount cal |\n");
    sb.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    String only = System.getProperty("stress.only", "");
    for (var c : cases()) {
      if (!c.name().contains(only)) continue;
      double[] sum = new double[11];
      double off = 0;
      for (long seed : SEEDS) {
        double[] m = run(c, seed, true);
        for (int k = 0; k < 11; k++) sum[k] += m[k] / SEEDS.length;
        off += run(c, seed, false)[0] / SEEDS.length;
      }
      sb.append(
          String.format(
              "| %s | %.1f | %.1f | %.1f | %.2f | %.0f | %.2f | %.1f | %.1f | %.1f | %.2f | %.2f | %.1f |%n",
              c.name(), sum[0], sum[1], sum[2], sum[3], sum[4], sum[5], sum[6], sum[7], sum[8],
              sum[9], sum[10], off));
    }
    System.out.println("\n" + sb);
  }
}
