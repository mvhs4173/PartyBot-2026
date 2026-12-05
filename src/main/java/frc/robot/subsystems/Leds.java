// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Percent;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;

import java.util.Map;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Leds extends SubsystemBase {
  private AddressableLED m_AddressableLED;
  private LEDPattern m_pattern;
  private AddressableLEDBuffer m_AddressableLEDBuffer;
  private int m_length;
  private int m_pwmPort;
  
  /** Creates a new Leds. */
  public Leds() {

   m_pwmPort = 1;
   m_length = 60;
   m_AddressableLED = new AddressableLED(m_pwmPort);
   m_AddressableLED.setLength(m_length);
   m_AddressableLEDBuffer = new AddressableLEDBuffer(m_length);
   setSanta();
   m_AddressableLED.setData(m_AddressableLEDBuffer);
   m_AddressableLED.start();
  }

  //public void setColor(Color color){
  // m_pattern = LEDPattern.solid(color);
  // }
  public void setSanta()  {
    m_pattern = LEDPattern.steps(Map.of(
      0, Color.kRed,
      0.33, Color.kWhite, 
      0.6, Color.kDarkGreen))
      .scrollAtRelativeSpeed(Percent.per(Second).of(25));
  }

 


  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    m_pattern.applyTo(m_AddressableLEDBuffer);
    m_AddressableLED.setData(m_AddressableLEDBuffer);
  }
}
