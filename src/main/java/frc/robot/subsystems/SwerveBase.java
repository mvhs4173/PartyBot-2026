package frc.robot.subsystems;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DrivebaseConstants;
import frc.robot.Constants.DrivebaseConstants.Modules;
import frc.robot.components.SwerveModule;

public class SwerveBase extends SubsystemBase {
  Modules[] swerveModulePresets = Modules.values();
  int amountModules = swerveModulePresets.length;
  SwerveModule[] swerveModules = new SwerveModule[amountModules];
  Translation2d[] swerveOffsets = new Translation2d[amountModules];
  Rotation2d savedAngle = new Rotation2d();
  PIDController spinCorrectionController;
  
  SwerveDriveKinematics kinematics;
  AHRS gyro = new AHRS(NavXComType.kMXP_SPI);

  public SwerveBase() {
    for (int i = 0; i < amountModules; i++) {
      this.swerveModules[i] = new SwerveModule(this.swerveModulePresets[i]);
      this.swerveOffsets[i] = this.swerveModulePresets[i].positionOffset;
    }
    this.kinematics = new SwerveDriveKinematics(swerveOffsets);
        spinCorrectionController = new PIDController(15, 5, 1);
        spinCorrectionController.enableContinuousInput(0, 1);
  }

  @Override
  public void periodic() {
    displayAngles();
  }

  public void resetGyro() {
    gyro.reset();
    savedAngle = new Rotation2d();
  }

  public Rotation2d getGyroYaw() {
    return Rotation2d.fromDegrees(gyro.getYaw());
  }

  public void drive(ChassisSpeeds speeds, Translation2d centerOfRotation) {     
    if (Math.abs(speeds.omegaRadiansPerSecond) < 0.01) {
      if (Math.sqrt(Math.pow(speeds.vxMetersPerSecond,2) + Math.pow(speeds.vyMetersPerSecond, 2)) > 0.01) {
        speeds = speeds.plus(new ChassisSpeeds(0, 0, 
        spinCorrectionController.calculate(getGyroYaw().getRotations() % 1, savedAngle.getRotations() % 1)));
      }
    } else {
      savedAngle = getGyroYaw();
      SmartDashboard.putNumber("saved angle", savedAngle.getDegrees());
    }
    SwerveModuleState[] moduleStates = kinematics.toSwerveModuleStates(speeds, centerOfRotation);
    SwerveDriveKinematics.desaturateWheelSpeeds(moduleStates, DrivebaseConstants.kMaxSpeedMPS);
    for (int i = 0; i < amountModules; i++) {
      swerveModules[i].setState(moduleStates[i]);
    }
  }

 

  public void displayAngles() {
    for (SwerveModule module : swerveModules) {
      SmartDashboard.putNumber(module.name+" Angle", module.getAngle().getDegrees());
    }
  }

  @Override
  public void simulationPeriodic() {
  }
}
