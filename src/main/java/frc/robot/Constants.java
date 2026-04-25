package frc.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;

public final class Constants {

  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;

    public static final int kBoost = 1;
    public static final int kZeroGyro = 5;
    public static final int kZeroJoystick = 6;

    public static final int kVomitCandy = 2;
    public static final double kVomitSpeed = 0.5;

    public static final double kBaseDriveSpeed = 1.35;
    public static final double kMaxRotSpeedRadPerSec = 12;
    public static final double kAcceleration = 1; //1.5
  }

  public static class DrivebaseConstants {
    private static final double kWheelWidthInches = 4;
    private static final double kDriveGearing = 1 / 6.67;
    private static final double kDriveMotorSpeedRPM = 5310;
    private static final double kEffectiveDriveRPS = (kDriveMotorSpeedRPM * kDriveGearing) / 60;
    private static final double kWheelCircumferenceFeet = (kWheelWidthInches * Math.PI) / 12;
    public static final double kMaxSpeedMPS = Units.feetToMeters(kEffectiveDriveRPS * kWheelCircumferenceFeet);//~13.5ft/s
    //public static final double kMaxWheelRPM = 800;
    //public static final double kMaxSwivelRPM = 90;

    public static final double kTurnProportialConstant = 6.5; // 5
    public static final double kTurnIntegralConstant = 0.0;
    public static final double kTurnDerivativeConstant = 0.3;

    public static final int kEncoderTicks = 1024; // Same for quadrature and absolute;

    //These two are used for module positions and center of rotation.
    public static final double kTrackWidthMeters = Units.inchesToMeters(16.5);
    public static final double kWheelBaseMeters = Units.inchesToMeters(12.5);
    public static final double kRobotLength = Units.inchesToMeters(22.75);
    public static final double kRobotWidth = Units.inchesToMeters(22.75);

    public enum Modules {
      kFrontLeft(4, 5, Rotation2d.fromDegrees(60.34), new Translation2d(kWheelBaseMeters/2,-kTrackWidthMeters/2),true), // 68
      kFrontRight(2, 3, Rotation2d.fromDegrees(113.55), new Translation2d(kWheelBaseMeters/2,kTrackWidthMeters/2),false),
      kBackLeft(6, 7, Rotation2d.fromDegrees(341.94), new Translation2d(-kWheelBaseMeters/2,-kTrackWidthMeters/2),true), // 349
      kBackRight(8, 9, Rotation2d.fromDegrees(300.65), new Translation2d(-kWheelBaseMeters/2,kTrackWidthMeters/2),false);


      public final int driveID;
      public final int turnID;
      public final Rotation2d encoderOffset;
      public final Translation2d positionOffset;
      public final boolean reversed;

      private Modules(int driveID, int turnID, Rotation2d encoderOffset, Translation2d positionOffset, Boolean reversed) {
        this.driveID = driveID;
        this.turnID = turnID;
        this.encoderOffset = encoderOffset;
        this.positionOffset = positionOffset;
        this.reversed = reversed;
      }
    }

  }

  public static class ManipulatorConstants {
    public static final int vomiterID = 24;
  }

}
