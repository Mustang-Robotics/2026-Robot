package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.photonvision.EstimatedRobotPose;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import frc.robot.Constants.DriveConstants;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;

/**
 * Tracks where the robot is on the field by blending wheel odometry, the two PhotonVision cameras
 * and QuestNav in one pose estimator.
 *
 * <p>Not a subsystem: DriveSubsystem owns it and calls {@link #update} once per loop with the
 * latest gyro angle and module positions.
 */
public class Localization {
  private final SwerveDrivePoseEstimator m_estimator;
  private final Vision m_vision = new Vision();
  private final QuestNav m_questNav = new QuestNav();
  private final Field2d m_field = new Field2d();

  private final StructArrayPublisher<Pose3d> m_allPosesPub;
  private final StructArrayPublisher<Pose3d> m_acceptedPosesPub;
  private final StructArrayPublisher<Pose3d> m_rejectedPosesPub;
  private final StructPublisher<Pose3d> m_latestPosePub;

  private double m_lastPoseTimestamp = -1;
  // FPGA time of the last QuestNav pose reset; Quest frames older than this are ignored
  private double m_lastQuestReset = -10;
  private boolean m_hasSeededPosition = false;

  // Latest sensor readings, needed to reset the estimator from inside update()
  private Rotation2d m_lastGyro;
  private SwerveModulePosition[] m_lastPositions;

  public Localization(Rotation2d gyroAngle, SwerveModulePosition[] modulePositions) {
    m_lastGyro = gyroAngle;
    m_lastPositions = modulePositions;
    m_estimator = new SwerveDrivePoseEstimator(
        DriveConstants.kDriveKinematics, gyroAngle, modulePositions, new Pose2d());

    var nt = NetworkTableInstance.getDefault();
    m_allPosesPub = nt.getStructArrayTopic("QuestNav/RobotPoses", Pose3d.struct).publish();
    m_acceptedPosesPub =
        nt.getStructArrayTopic("QuestNav/RobotPosesAccepted", Pose3d.struct).publish();
    m_rejectedPosesPub =
        nt.getStructArrayTopic("QuestNav/RobotPosesRejected", Pose3d.struct).publish();
    m_latestPosePub = nt.getStructTopic("QuestNav/LatestRobotPose", Pose3d.struct).publish();

    m_questNav.setVersionCheckEnabled(false);

    m_questNav.onConnected(() ->
        System.out.println("Quest connected!"));
    m_questNav.onDisconnected(() ->
        DriverStation.reportWarning("Quest disconnected!", false));
    m_questNav.onTrackingAcquired(() ->
        System.out.println("Quest tracking acquired!"));
    m_questNav.onTrackingLost(() ->
        DriverStation.reportWarning("Quest tracking lost!", false));
    m_questNav.onLowBattery((int) Constants.Vision.BATTERY_LOW_PERCENT, level ->
        DriverStation.reportWarning("Quest battery low: " + level + "%", false));
    m_questNav.onCommandSuccess(response ->
        System.out.println("Pose reset succeeded: " + response.getCommandId()));
    m_questNav.onCommandFailure(response ->
        DriverStation.reportError(
            "Pose reset failed: " + response.getErrorMessage(), false));
  }

  /**
   * Updates the pose estimate. Call once per loop.
   *
   * @param robotRelativeSpeeds used to only re-seed QuestNav while nearly stopped
   */
  public void update(
      Rotation2d gyroAngle, SwerveModulePosition[] modulePositions, ChassisSpeeds robotRelativeSpeeds) {
    m_lastGyro = gyroAngle;
    m_lastPositions = modulePositions;

    m_field.setRobotPose(m_estimator.getEstimatedPosition());
    SmartDashboard.putData("pose", m_field);

    m_estimator.update(gyroAngle, modulePositions);

    m_questNav.commandPeriodic();

    SmartDashboard.putBoolean("Position Seeded", m_hasSeededPosition);

    addCameraEstimate(
        m_vision.getFrontEstimatedGlobalPose(), m_vision.getEstimationStdDevsFront(), "Front",
        robotRelativeSpeeds);
    addCameraEstimate(
        m_vision.getBackEstimatedGlobalPose(), m_vision.getEstimationStdDevsBack(), "Back",
        robotRelativeSpeeds);

    updateQuestNav();
  }

  /** The current best estimate of the robot's pose on the field. */
  public Pose2d getPose() {
    return m_estimator.getEstimatedPosition();
  }

  /** Resets the pose estimator and QuestNav to the given pose. */
  public void resetPose(Rotation2d gyroAngle, SwerveModulePosition[] modulePositions, Pose2d pose) {
    m_hasSeededPosition = true;
    m_estimator.resetPosition(gyroAngle, modulePositions, pose);
    resetQuest(pose);
  }

  private void addCameraEstimate(
      Optional<EstimatedRobotPose> estimate, Matrix<N3, N1> stdDevs, String camera,
      ChassisSpeeds robotRelativeSpeeds) {
    estimate.ifPresent(est -> {
      Pose2d visionPose = est.estimatedPose.toPose2d();
      boolean isMultiTag = est.targetsUsed.size() > 1;

      // Bypass lane: allow multi-tag through or enforce the 1m filter on single tags
      if (isMultiTag || isVisionPoseValid(visionPose)) {
        m_estimator.addVisionMeasurement(visionPose, est.timestampSeconds, stdDevs);

        if (isMultiTag) {
          maybeReseedQuest(visionPose, stdDevs, camera, robotRelativeSpeeds);
        }
      }
    });
  }

  /**
   * Seeds the pose from the first multi-tag fix, then re-seeds QuestNav only when it has clearly
   * drifted. Small drift is left to the pose estimator, which already blends Quest and cameras.
   */
  private void maybeReseedQuest(
      Pose2d visionPose, Matrix<N3, N1> stdDevs, String camera, ChassisSpeeds speeds) {
    double now = Timer.getTimestamp();
    if (!m_hasSeededPosition) {
      resetPose(m_lastGyro, m_lastPositions, visionPose); // seeds both the estimator and QuestNav
      return;
    }

    double cameraNoise = stdDevs.get(0, 0);
    double drift = getPose().getTranslation().getDistance(visionPose.getTranslation());
    SmartDashboard.putNumber(camera + " Drift", drift);
    SmartDashboard.putNumber(camera + " Noise", cameraNoise);

    boolean nearlyStopped = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) < 0.2
        && Math.abs(speeds.omegaRadiansPerSecond) < 0.3;

    if (nearlyStopped && cameraNoise < 0.15 && drift > 0.30 && now - m_lastQuestReset > 2.0) {
      // Keep the current heading; the gyro/Quest heading is usually better than a single camera's
      resetQuest(new Pose2d(visionPose.getTranslation(), getPose().getRotation()));
    }
  }

  private void updateQuestNav() {
    // Publish device diagnostics
    SmartDashboard.putBoolean("QuestNav/Connected", m_questNav.isConnected());
    SmartDashboard.putBoolean("QuestNav/Tracking", m_questNav.isTracking());
    SmartDashboard.putNumber("QuestNav/Latency", m_questNav.getLatency());
    m_questNav.getBatteryPercent().ifPresent(b -> {
      SmartDashboard.putNumber("QuestNav/Battery%", b);
      if (b < Constants.Vision.BATTERY_CRITICAL_PERCENT) {
        DriverStation.reportWarning("Quest battery CRITICAL: " + b + "%", false);
      }
    });
    m_questNav.getTrackingLostCounter().ifPresent(
        c -> SmartDashboard.putNumber("QuestNav/TrackingLostCount", c));

    // Process all unread pose frames
    PoseFrame[] frames = m_questNav.getAllUnreadPoseFrames();
    SmartDashboard.putNumber("QuestNav/UnreadFrames", frames.length);

    List<Pose3d> allPoses = new ArrayList<>();
    List<Pose3d> acceptedPoses = new ArrayList<>();
    List<Pose3d> rejectedPoses = new ArrayList<>();

    for (PoseFrame frame : frames) {
      Pose3d questPose = frame.questPose3d();
      Pose3d robotPose = questPose.plus(Constants.Vision.ROBOT_TO_QUEST.inverse());

      allPoses.add(robotPose);

      // Skip frames captured before (or just after) the last Quest reset; they are in the old frame
      if (frame.dataTimestamp() < m_lastQuestReset + 0.1) {
        rejectedPoses.add(robotPose);
        continue;
      }

      if (isOffField(robotPose)) {
        rejectedPoses.add(robotPose);
        continue;
      }

      acceptedPoses.add(robotPose);

      if (frame.isTracking() && m_hasSeededPosition) {
        m_estimator.addVisionMeasurement(
            robotPose.toPose2d(), frame.dataTimestamp(), Constants.Vision.QUESTNAV_STD_DEVS);
      }

      m_lastPoseTimestamp = frame.dataTimestamp();
    }

    // Publish pose arrays for AdvantageScope 3D field visualization
    m_allPosesPub.set(allPoses.toArray(Pose3d[]::new));
    m_acceptedPosesPub.set(acceptedPoses.toArray(Pose3d[]::new));
    m_rejectedPosesPub.set(rejectedPoses.toArray(Pose3d[]::new));

    if (!allPoses.isEmpty()) {
      m_latestPosePub.set(allPoses.get(allPoses.size() - 1));
    }

    if (m_lastPoseTimestamp > 0) {
      SmartDashboard.putNumber(
          "QuestNav/TimeSinceLastPose", Timer.getTimestamp() - m_lastPoseTimestamp);
    }
  }

  /** Moves QuestNav to the given robot pose and ignores its older frames. */
  private void resetQuest(Pose2d robotPose) {
    Pose3d questPose = new Pose3d(robotPose).plus(Constants.Vision.ROBOT_TO_QUEST);
    m_questNav.setPose(questPose);
    m_lastQuestReset = Timer.getTimestamp();
  }

  private boolean isOffField(Pose3d pose) {
    return pose.getX() < 0.0
        || pose.getX() > Constants.Vision.kTagLayout.getFieldLength()
        || pose.getY() < 0.0
        || pose.getY() > Constants.Vision.kTagLayout.getFieldWidth();
  }

  private boolean isVisionPoseValid(Pose2d visionPose) {
    // If we haven't seeded yet, we have to assume the first multi-tag lock is correct
    if (!m_hasSeededPosition) return true;

    // Reject the measurement if it's more than 1.0 meter away from our current estimate
    return getPose().getTranslation().getDistance(visionPose.getTranslation()) < 1.0;
  }
}
