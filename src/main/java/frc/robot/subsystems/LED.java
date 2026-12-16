package frc.robot.subsystems;


import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Status lights. Every loop it shows the shot status from the {@link ShotCalculator}:
 * green = in range for a hub shot, red = too close to the hub, blue = passing.
 * The light blinks shortly before each hub shift and before endgame.
 */
public class LED extends SubsystemBase {
    private final ShotCalculator m_shot;
    private final AddressableLED m_led = new AddressableLED(0);
    private final AddressableLEDBuffer m_buffer = new AddressableLEDBuffer(18);
    private LEDPattern red = LEDPattern.solid(Color.kGreen);
    private LEDPattern blue = LEDPattern.solid(Color.kBlue);
    private LEDPattern green = LEDPattern.solid(Color.kRed);
    private LEDPattern yellow = LEDPattern.solid(Color.kYellow);
    private LEDPattern pink = LEDPattern.solid(Color.kTeal);
    private LEDPattern blinkred = LEDPattern.solid(Color.kGreen).blink( Seconds.of(0.05));
    private LEDPattern blinkblue = LEDPattern.solid(Color.kBlue).blink( Seconds.of(0.05));
    private LEDPattern blinkgreen = LEDPattern.solid(Color.kRed).blink( Seconds.of(0.05));
    private LEDPattern blinkyellow = LEDPattern.solid(Color.kYellow).blink( Seconds.of(0.05));
    private LEDPattern blinkpink = LEDPattern.solid(Color.kTeal).blink( Seconds.of(0.05));
    
    public LED (ShotCalculator shot){
        m_shot = shot;
        m_led.setLength(m_buffer.getLength());
        m_led.setData(m_buffer);
        m_led.start();
    }

    public void SolidGreen(){
        green.applyTo(m_buffer);
        m_led.setData(m_buffer);
    }

    public void SolidRed(){
        red.applyTo(m_buffer);
        m_led.setData(m_buffer);
    }

    public void SolidBlue(){
        blue.applyTo(m_buffer);
        m_led.setData(m_buffer);
    }

    public void SolidYellow(){
        yellow.applyTo(m_buffer);
        m_led.setData(m_buffer);
    }

    public void SolidPink(){
        pink.applyTo(m_buffer);
        m_led.setData(m_buffer);
    }

    public void BlinkGreen(){
        blinkgreen.applyTo(m_buffer);
        m_led.setData(m_buffer);
    }

    public void BlinkRed(){
        blinkred.applyTo(m_buffer);
        m_led.setData(m_buffer);
    }

    public void BlinkBlue(){
        blinkblue.applyTo(m_buffer);
        m_led.setData(m_buffer);
    }

    public void BlinkYellow(){
        blinkyellow.applyTo(m_buffer);
        m_led.setData(m_buffer);
    }

    public void BlinkPink(){
        blinkpink.applyTo(m_buffer);
        m_led.setData(m_buffer);
    }

    @Override
    public void periodic() {
        boolean warning = warningLight();
        if (m_shot.isPassing()) {
            if (warning) BlinkBlue(); else SolidBlue();
        } else if (m_shot.getDistance() > ShotCalculator.MIN_HUB_DISTANCE) {
            if (warning) BlinkGreen(); else SolidGreen();
        } else {
            if (warning) BlinkRed(); else SolidRed();
        }
    }

    /** True in the few seconds before each hub shift and before endgame. */
    public static boolean warningLight(){
      double matchTime = DriverStation.getMatchTime();
      return (matchTime <= 135 && matchTime > 130) || // Before Shift 1
          (matchTime <= 112 && matchTime > 105) || // Before Shift 2
          (matchTime <= 87  && matchTime > 80)  || // Before Shift 3
          (matchTime <= 62  && matchTime > 55)  || // Before Shift 4
          (matchTime <= 37  && matchTime > 30)  ||
          (matchTime <= 7   && matchTime > 0);     // Before Endgame
    }
}