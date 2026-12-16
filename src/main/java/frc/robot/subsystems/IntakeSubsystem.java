package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;

import frc.robot.Configs;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class IntakeSubsystem extends SubsystemBase {

    private final SparkMax m_extend = new SparkMax(34, MotorType.kBrushless);
    private SparkClosedLoopController ExtendClosedLoopController = m_extend.getClosedLoopController();
    public final AbsoluteEncoder extendEncoder = m_extend.getAbsoluteEncoder();
    public double extendTarget = 0.003;

    private final SparkMax m_intake = new SparkMax(7, MotorType.kBrushless);

    

    public IntakeSubsystem(){
        m_intake.configure(
          Configs.Intake.IntakeConfig,
          ResetMode.kResetSafeParameters,
          PersistMode.kPersistParameters);

        m_extend.configure(
          Configs.Intake.ExtendConfig,
          ResetMode.kResetSafeParameters,
          PersistMode.kPersistParameters);

    }

    public void setPercent(double percent){
      m_intake.set(percent);
    }

  public void changeSetpoint(double setpoint) {
    extendTarget = setpoint;
  }

  /*private void moveToSetpoint() {
    ExtendClosedLoopController.setSetpoint(
      extendTarget, ControlType.kPosition, ClosedLoopSlot.kSlot0, 0.29256*calcArmAngle());
  }*/

  private void moveToSetpoint() {
    // Calculate how far we are from the goal. The absolute encoder wraps from 1 back to 0, so take
    // the short way around (e.g. 0.99 vs 0.003 is 0.013 away, not 0.987).
    double error = Math.abs(MathUtil.inputModulus(extendEncoder.getPosition() - extendTarget, -0.5, 0.5));
    
    // Choose a threshold (e.g., 0.015 rotations or ~5 degrees) 
    // to decide when to "Lock" the position.
    double arrivalThreshold = 0.04; 

    if (error < arrivalThreshold) {
        // --- HOLD MODE ---
        // Uses Slot 1 (Pure Position) to fight displacement without profile resets.
        ExtendClosedLoopController.setSetpoint(
            extendTarget, 
            ControlType.kPosition, 
            ClosedLoopSlot.kSlot1, 
            0.29256 * calcArmAngle()
        );
    } else {
        // --- TRAVEL MODE ---
        // Uses Slot 0 (MAXMotion) for smooth acceleration.
        ExtendClosedLoopController.setSetpoint(
            extendTarget, 
            ControlType.kMAXMotionPositionControl, 
            ClosedLoopSlot.kSlot0, 
            0.29256 * calcArmAngle()
        );
    }
}


  public double getSetpoint() {
    return extendTarget;
  }

  private double calcArmAngle() {
    return Math.cos(extendEncoder.getPosition()*2*Math.PI);
  }



  @Override
  public void periodic() {
    moveToSetpoint();
  }
}