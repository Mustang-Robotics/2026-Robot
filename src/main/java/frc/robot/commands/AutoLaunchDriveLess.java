package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.LauncherSubsystem;

/**
 * Autonomous shot from wherever the robot is: holds position, turns to the shot heading, spins up
 * and feeds. Never finishes on its own, so give it a timeout in the auto.
 */
public class AutoLaunchDriveLess extends Command {
    private final DriveSubsystem m_drive;
    private final LauncherSubsystem m_launcher;
    private final ProfiledPIDController m_RotationPID;
    private final IntakeSubsystem m_intake;
    
    private double intakeSetpoint;
    private boolean m_isFeeding = false; // Tracks if we are currently in a firing sequence

    public AutoLaunchDriveLess(LauncherSubsystem launcher, ProfiledPIDController PID, DriveSubsystem drive, IntakeSubsystem intake) {
        m_drive = drive;
        m_launcher = launcher;
        m_RotationPID = PID;
        m_intake = intake;

        addRequirements(m_drive, m_launcher, m_intake);
    }

    private boolean distanceCheck() {
        // Passes have no minimum distance; hub shots must be far enough away
        return m_drive.getShot().isDistanceValid();
    }

    @Override
    public void initialize() {
        // Reset the Profiled PID with current position AND velocity 
        // This prevents the "wrong way jerk" by matching the robot's existing momentum
        double currentAngle = m_drive.convertGyroAngle(m_drive.getAngle());
        double currentVelocity = m_drive.getTurnRate(); 
        
        m_RotationPID.reset(currentAngle, currentVelocity);
        
        intakeSetpoint = 0.0;
        m_intake.setPercent(.3);
        m_isFeeding = false; // Reset firing state

    }

    @Override
    public void execute() {
        // 1. Hold position & Rotate (shoot in place)
        // Passing the converted gyro directly to the PID (which has continuous input enabled)
        m_drive.drive(
                0,
                0,
                m_RotationPID.calculate(m_drive.convertGyroAngle(m_drive.getAngle()), m_drive.getShot().getRotationSetpoint()),
                false);

        // 2. Update Subsystem Targets
        m_launcher.setSpeed(m_drive.getShot().getRPM());
        m_intake.changeSetpoint(intakeSetpoint);

        // 3. Hysteresis Logic for Rapid Fire
        double currentRPM = m_launcher.shooterEncoder.getVelocity();
        double shooterError = Math.abs(m_launcher.targetSpeed - currentRPM);
        boolean rotationAligned = MathUtil.isNear(m_drive.getShot().getRotationSetpoint(), m_drive.convertGyroAngle(m_drive.getAngle()), m_drive.getShot().getTolerance());
        
        if (!m_isFeeding) {
            // Precision Start: Only start feeding if we are within 100 RPM and aligned
            if (shooterError < 100 && rotationAligned && distanceCheck()) {
                m_isFeeding = true;
            }
        } else {
            // Aggressive Hold: Keep feeding even if RPM drops, as long as it stays within 500 RPM
            // If the robot is bumped and rotation is lost, stop feeding immediately for safety
            if (shooterError > 500 || !rotationAligned || !distanceCheck()) {
                m_isFeeding = false;
            }
        }

        // 4. Actuate Feeder and Intake
        if (m_isFeeding) {
            m_launcher.feed();
            
            // Increment intake setpoint to push balls toward the shooter
            if (!m_launcher.isJammed()) {
                intakeSetpoint += 0.006;
            }
        } else {
            m_launcher.feedOff();
            // Optional: Pull intake setpoint back slightly to prevent "pre-loading" jams
            // intakeSetpoint = MathUtil.clamp(intakeSetpoint - 0.001, 0.0, 0.25); 
        }

        intakeSetpoint = MathUtil.clamp(intakeSetpoint, 0.0, 0.25);
    }

    @Override
    public void end(boolean interrupted) {
        m_launcher.feedOff();
        m_isFeeding = false;
    }

    @Override
    public boolean isFinished() {
        // Runs until the auto's timeout ends it
        return false;
    }
}