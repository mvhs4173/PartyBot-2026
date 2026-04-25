package frc.robot.commands;

import static edu.wpi.first.units.Units.Rotation;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.IntSupplier;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.OperatorConstants;
import frc.robot.Constants.DrivebaseConstants;
import frc.robot.subsystems.SwerveBase;

public class ArcadeDrive extends Command {
  SwerveBase subsystem;
  DoubleSupplier xInput, yInput, rInput;
  BooleanSupplier boostInput, chassisDrive;
  IntSupplier povInput;
  SlewRateLimiter translationalLimiter, rotationalLimiter;
  PIDController rotationController;
  
  public ArcadeDrive(SwerveBase subsystem, DoubleSupplier xInput, DoubleSupplier yInput, DoubleSupplier rInput, BooleanSupplier boostInput, BooleanSupplier chassisDrive, IntSupplier povInput) {
    this.subsystem = subsystem;
    this.xInput = xInput;
    this.yInput = yInput;
    this.rInput = rInput;
    this.boostInput = boostInput;
    this.chassisDrive = chassisDrive;
    this.povInput = povInput;
    translationalLimiter = new SlewRateLimiter(OperatorConstants.kAcceleration, -9999, 0);
    rotationalLimiter = new SlewRateLimiter(OperatorConstants.kAcceleration*4);
    rotationController = new PIDController(25, 4, 3);
    rotationController.enableContinuousInput(0, 1);
    rotationController.setTolerance(0.0625);
    addRequirements(subsystem);
  }

  private Translation2d getCenterOfRotation(){
    int angle = povInput.getAsInt();
        if (angle == -1) {
            return Translation2d.kZero;
        }
        Translation2d pose = new Translation2d(Math.sqrt(2),Rotation2d.fromDegrees(angle));
        pose = new Translation2d(
          MathUtil.clamp(pose.getX(), -1, 1),
          MathUtil.clamp(pose.getY(), -1, 1));
        return new Translation2d(
          pose.getX()*(DrivebaseConstants.kRobotLength/2),
          pose.getY()*(DrivebaseConstants.kRobotWidth/2));
  }

  @Override
  public void execute() {
    double horizontalInput = (Math.abs(xInput.getAsDouble()) < 0.2) ? 0 : xInput.getAsDouble();
    double verticalInput = (Math.abs(yInput.getAsDouble()) < 0.2) ? 0 : -yInput.getAsDouble();
    double rotationalInput = (Math.abs(rInput.getAsDouble()) < 0.2) ? 0 : rInput.getAsDouble();
    Translation2d translation = new Translation2d(verticalInput, horizontalInput); // Make translational input easier to work with
    translation = new Translation2d(translationalLimiter.calculate(translation.getNorm()),translation.getAngle());
    rotationalInput = rotationalLimiter.calculate(rotationalInput);
    double speedMult = (boostInput.getAsBoolean()) ? DrivebaseConstants.kMaxSpeedMPS : OperatorConstants.kBaseDriveSpeed;
    double rotation = rotationController.calculate(subsystem.getGyroYaw().getRotations() % 1, new Rotation2d(rInput.getAsDouble()).getRotations() % 1);// Get rotational speed from input
    ChassisSpeeds speeds = new ChassisSpeeds(translation.getX(), translation.getY(), rotation); // Create robot-oriented drive speeds
    if (!chassisDrive.getAsBoolean()) {
      speeds = ChassisSpeeds.fromFieldRelativeSpeeds(speeds, subsystem.getGyroYaw()); // Convert to field-oriented drive speeds
    }
    speeds = speeds.times(speedMult);
    SmartDashboard.putString("speeds",speeds.toString());
    subsystem.drive(speeds, getCenterOfRotation()); // Apply drive speeds to swerve motors
  }

  @Override
  public void end(boolean interrupted) {
    subsystem.drive(new ChassisSpeeds(0, 0, 0), new Translation2d());
  }
}
