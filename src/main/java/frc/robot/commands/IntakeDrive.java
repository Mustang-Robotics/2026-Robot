package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.IntakeSubsystem;

public class IntakeDrive extends Command{
    private double m_rotationSetpoint = 0;
    DriveSubsystem m_drive;
    CommandXboxController m_controller;
    ProfiledPIDController m_PID;
    IntakeSubsystem m_intake;

    public IntakeDrive(DriveSubsystem drive, CommandXboxController controller, ProfiledPIDController PID, IntakeSubsystem intake){
        m_drive = drive;
        m_controller = controller;
        m_PID = PID;
        m_intake = intake;

        addRequirements(m_drive, m_intake);
    }

    private double convertAngle(double angle) {
        double result = angle % 360;
        if (result < 0) {
            result += 360;
        }
        return result;
    }

    private double driveStickAngle(double x, double y) {
        double result = Math.toDegrees(Math.atan2(y,x));
        return result;
    }

    private double allianceCheck() {
        boolean red = false;
        var alliance = DriverStation.getAlliance();
        double plusAngle = 0;
        if(alliance.isPresent()) {
          red = alliance.get() == DriverStation.Alliance.Red;
        }
        if(red){
          plusAngle = 180;
        }else {
            plusAngle = 0;
        }

        return plusAngle;
    }

    @Override
    public void initialize() {
        // Reset the Profiled PID with current position AND velocity 
        // This prevents the "wrong way jerk" by matching the robot's existing momentum
        double currentAngle = m_drive.convertGyroAngle(m_drive.getAngle());
        double currentVelocity = m_drive.getTurnRate(); 
        
        m_PID.reset(currentAngle, currentVelocity);
        
        m_intake.setPercent(1);
        m_intake.changeSetpoint(0.003);
    }

    @Override
    public void execute(){
        // Deadband left-stick inputs once and reuse
        double xInput = MathUtil.applyDeadband(m_controller.getRawAxis(1), OIConstants.kDriveDeadband);
        double yInput = MathUtil.applyDeadband(m_controller.getRawAxis(0), OIConstants.kDriveDeadband);

        m_rotationSetpoint = convertAngle(driveStickAngle(xInput, yInput)) + allianceCheck();

        // Only apply PID rotation when there is a translation input on the left stick
        double rot = 0;
        if (Math.hypot(xInput, yInput) > 0) {
            rot = m_PID.calculate(convertAngle(m_drive.getAngle()), m_rotationSetpoint);
        }else{
            rot = -MathUtil.applyDeadband(m_controller.getRawAxis(4), OIConstants.kDriveDeadband);
        }

        m_drive.drive(
                -xInput,
                -yInput,
                rot,
                true);
    }

    @Override
    public boolean isFinished(){
        return false;
    }
}