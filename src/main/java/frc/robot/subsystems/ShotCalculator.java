package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants.Launcher;

/**
 * Works out where to aim and how fast to spin the launcher, including shooting on the move.
 *
 * <p>Not a subsystem: it owns no hardware. DriveSubsystem calls {@link #update} once per loop with
 * the latest pose and speeds, and commands read the results through the getters.
 */
public class ShotCalculator {
  // Field locations (meters, blue-origin field coordinates)
  private static final double BLUE_HUB_X = 4.626;
  private static final double RED_HUB_X = 11.915;
  private static final double HUB_Y = 4.035;
  private static final double BLUE_PASS_X = 3.813;
  private static final double RED_PASS_X = 12.728;
  private static final double PASS_Y_RIGHT = 2.017;
  private static final double PASS_Y_LEFT = 6.052;

  /** Closest distance (meters) a hub shot can score from, due to the hub's geometry. */
  public static final double MIN_HUB_DISTANCE = 2.436;

  private static final double LAUNCH_ANGLE_RADS = Math.toRadians(65.0);

  private Translation2d m_aimLocation = new Translation2d(BLUE_HUB_X, HUB_Y);
  private boolean m_passing = false;
  private double m_rotationSetpoint = 0.0;
  private double m_rpm = 0.0;
  private double m_distance = 0.0;
  private double m_timeOfFlight = 0.0;
  private double m_tolerance = 5.0;

  /** Recomputes the aim point, heading, RPM and tolerance. Call once per loop. */
  public void update(Pose2d pose, ChassisSpeeds fieldRelativeSpeeds, boolean redAlliance) {
    Translation2d robotPos = pose.getTranslation();

    // In our own alliance zone aim at the hub; otherwise pass to the near side of our zone
    boolean inAllianceZone = redAlliance ? robotPos.getX() > RED_HUB_X : robotPos.getX() < BLUE_HUB_X;
    if (inAllianceZone) {
      m_passing = false;
      m_aimLocation = new Translation2d(redAlliance ? RED_HUB_X : BLUE_HUB_X, HUB_Y);
    } else {
      m_passing = true;
      double passY = robotPos.getY() < HUB_Y ? PASS_Y_RIGHT : PASS_Y_LEFT;
      m_aimLocation = new Translation2d(redAlliance ? RED_PASS_X : BLUE_PASS_X, passY);
    }

    Translation2d predicted = getPredictedTargetPosition(robotPos, m_aimLocation, fieldRelativeSpeeds);
    Translation2d toTarget = predicted.minus(robotPos);
    m_rotationSetpoint = wrapDegrees(Math.toDegrees(Math.atan2(toTarget.getY(), toTarget.getX())));

    // Allowed aim error: 5 deg up close, narrowing to 2.5 deg at 5 m (hub shots only)
    if (robotPos.getX() < BLUE_HUB_X || robotPos.getX() > RED_HUB_X) {
      double distanceMeters = robotPos.getDistance(m_aimLocation);
      double slope = (2.5 - 5.0) / (5.0 - MIN_HUB_DISTANCE);
      double dynamicTolerance = 5.0 + (slope * (distanceMeters - MIN_HUB_DISTANCE));
      m_tolerance = MathUtil.clamp(dynamicTolerance, 2.5, 5.0);
    } else {
      m_tolerance = 5;
    }
  }

  /**
   * Shoot on the move: the ball keeps the robot's velocity after it leaves, so aim at a "virtual
   * target" shifted back by robotVelocity x timeOfFlight and shoot as if standing still. This one
   * shift handles motion in every direction (sideways becomes aim lead, toward/away becomes a
   * shorter/longer distance). Time of flight depends on distance, so iterate until it settles.
   */
  private Translation2d getPredictedTargetPosition(
      Translation2d robotPos, Translation2d targetPos, ChassisSpeeds robotVelocity) {
    Translation2d predictedPos = targetPos;
    double timeOfFlight = m_timeOfFlight;
    double rpm = m_rpm;
    double distance = m_distance;

    for (int i = 0; i < 5; i++) {
      distance = robotPos.getDistance(predictedPos);
      rpm = Launcher.rpmTable.get(distance);
      double horizontalVel =
          (rpm * 4 * Math.PI * 0.3048 / 60 / 12 / 2.222) * Math.cos(LAUNCH_ANGLE_RADS);
      timeOfFlight = distance / horizontalVel;
      predictedPos = new Translation2d(
          targetPos.getX() - (robotVelocity.vxMetersPerSecond * timeOfFlight),
          targetPos.getY() - (robotVelocity.vyMetersPerSecond * timeOfFlight));
    }

    m_rpm = rpm;
    m_timeOfFlight = timeOfFlight;
    m_distance = distance;
    return predictedPos;
  }

  /** Field heading (0-360 deg) the robot should face to make the shot. */
  public double getRotationSetpoint() {
    return m_rotationSetpoint;
  }

  /** Launcher speed for the shot, in RPM. */
  public double getRPM() {
    return m_rpm;
  }

  /** Distance to the (shifted) target, in meters. */
  public double getDistance() {
    return m_distance;
  }

  /** How far off the heading may be (degrees) and still fire. */
  public double getTolerance() {
    return m_tolerance;
  }

  /** True when outside our alliance zone and aiming at a pass point instead of the hub. */
  public boolean isPassing() {
    return m_passing;
  }

  /** The real (unshifted) target: the hub or the pass point. */
  public Translation2d getAimLocation() {
    return m_aimLocation;
  }

  /**
   * True when a shot is allowed from here. Passes have no minimum distance; hub shots must be at
   * least {@link #MIN_HUB_DISTANCE} away because of the hub's geometry.
   */
  public boolean isDistanceValid() {
    return m_passing || m_distance > MIN_HUB_DISTANCE;
  }

  /** Wraps an angle in degrees into the range [0, 360). */
  public static double wrapDegrees(double angle) {
    double result = angle % 360;
    if (result < 0) {
      result += 360;
    }
    return result;
  }
}
