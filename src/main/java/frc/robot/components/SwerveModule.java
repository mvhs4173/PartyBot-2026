package frc.robot.components;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.FeedbackDevice;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.can.WPI_TalonSRX;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants.DrivebaseConstants;
import frc.robot.Constants.DrivebaseConstants.Modules;

public class SwerveModule {
    public Translation2d offsetFromGyro;
    WPI_TalonSRX drive, turn;
    PIDController turnController;
    Rotation2d encoderOffset;
    public String name;
    double reversedMod;
    LinearFilter encoderFilter;

    public SwerveModule(Modules moduleInfo) {
        turnController = new PIDController(
                DrivebaseConstants.kTurnProportialConstant,
                DrivebaseConstants.kTurnIntegralConstant,
                DrivebaseConstants.kTurnDerivativeConstant);
        turnController.enableContinuousInput(0, 1);
        drive = new WPI_TalonSRX(moduleInfo.driveID);
        drive.configFactoryDefault();
        drive.setNeutralMode(NeutralMode.Coast);
        turn = new WPI_TalonSRX(moduleInfo.turnID);
        turn.configFactoryDefault();
        turn.configSelectedFeedbackSensor(FeedbackDevice.Analog, 0, 10);
        encoderFilter = LinearFilter.singlePoleIIR(0.1, 0.02);
        setTurnBrake(true);
        encoderOffset = moduleInfo.encoderOffset;
        this.name = moduleInfo.name();
        reversedMod = (moduleInfo.reversed) ? -1 : 1;
    }

    public void setState(SwerveModuleState state) {
        state.optimize(getAngle());
        setDriveSpeed(state.speedMetersPerSecond);
        setAngle(state.angle);
    }

    private void setDriveSpeed(double velocityMPS) {
        setDrive(velocityMPS/DrivebaseConstants.kMaxSpeedMPS);
    }

    private void setDrive(double percent) {
        drive.setVoltage(12 * percent * reversedMod);
    }

    public Rotation2d getAngle() {
        return Rotation2d.fromRotations(
            (-encoderFilter.calculate(turn.getSelectedSensorPosition()) / DrivebaseConstants.kEncoderTicks)).minus(encoderOffset);
    }

    private void setAngle(Rotation2d angle) {
        turnController.setSetpoint(angle.getRotations());
        setTurnMotor(-turnController.calculate(getAngle().getRotations()));
    }

    private void setTurnMotor(double percent) {
        turn.set(ControlMode.PercentOutput, percent);
    }

    public void setTurnBrake(Boolean brakeState) {
        turn.setNeutralMode(brakeState ? NeutralMode.Brake : NeutralMode.Coast);
    }

    public void update() {
        setTurnMotor(turnController.calculate(getAngle().getRotations()));
    }
}
