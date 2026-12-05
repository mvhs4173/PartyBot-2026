
package frc.robot;

import frc.robot.Constants.ManipulatorConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.ArcadeDrive;
import frc.robot.commands.Drive;
import frc.robot.subsystems.Leds;
import frc.robot.subsystems.SwerveBase;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;

public class RobotContainer {
  private final SwerveBase m_swerveBase = new SwerveBase();
  private final TalonSRX candyVomiter = new TalonSRX(ManipulatorConstants.vomiterID);
  private Leds m_Leds = new Leds();

  private boolean useXbox;
  private final Joystick joystick = new Joystick(0);
  private final XboxController controller = new XboxController(0);

  public RobotContainer() {
    useXbox = true;
    configureBindings();
  }

  private void configureBindings() {
    if (useXbox) {
      new JoystickButton(controller, XboxController.Button.kY.value).onTrue(new InstantCommand(m_swerveBase::resetGyro));
      m_swerveBase.setDefaultCommand(new Drive(m_swerveBase,
          () -> controller.getLeftX(), () -> controller.getLeftY(), () -> controller.getRightX(),
          () -> controller.getRightTriggerAxis()>0.2, ()->controller.getLeftBumperButton(), () -> controller.getPOV()));
      new JoystickButton(controller, XboxController.Button.kA.value)
      .onTrue(new InstantCommand(()->{candyVomiter.set(ControlMode.PercentOutput,OperatorConstants.kVomitSpeed);})
      .alongWith(new InstantCommand(()->controller.setRumble(RumbleType.kRightRumble, 1))))
      .onFalse(new InstantCommand(()->{candyVomiter.set(ControlMode.Disabled, 0);})
      .alongWith(new InstantCommand(()->controller.setRumble(RumbleType.kRightRumble, 0))));
      new JoystickButton(controller, XboxController.Button.kRightBumper.value).whileTrue(
        new ArcadeDrive(m_swerveBase,
          () -> controller.getLeftX(), () -> controller.getLeftY(), () -> Math.atan2(controller.getRightX(), -controller.getRightY()),
          () -> controller.getRightTriggerAxis()>0.2, ()->controller.getLeftBumperButton(), () -> controller.getPOV()));
    } else {
      new JoystickButton(joystick, OperatorConstants.kZeroGyro).onTrue(new InstantCommand(m_swerveBase::resetGyro));
      new JoystickButton(joystick, OperatorConstants.kZeroJoystick).onTrue(new InstantCommand(joystick::zero));
      m_swerveBase.setDefaultCommand(new Drive(m_swerveBase,
          () -> joystick.getXAxis(), () -> joystick.getYAxis(), () -> joystick.getRot(),
          () -> joystick.getRawButton(1),()->joystick.getRawButton(7), () -> joystick.getPOV()));

      new JoystickButton(joystick, OperatorConstants.kVomitCandy)
      .onTrue(new InstantCommand(()->{candyVomiter.set(ControlMode.PercentOutput,OperatorConstants.kVomitSpeed);}))
      .onFalse(new InstantCommand(()->{candyVomiter.set(ControlMode.Disabled, 0);}));
      }
  }

  public void onInit() {
    //joystick.zero();
    //m_swerveBase.resetGyro();
  }

  public Command getAutonomousCommand() {
    return new InstantCommand();
  }
}
