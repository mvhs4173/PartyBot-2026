package frc.robot;

import edu.wpi.first.wpilibj.GenericHID;

public class Joystick extends GenericHID{
    static final double deadzone = 0.5;
    double[] zeroedPosition = {0,0,0};

    public Joystick(int port) {
        super(port);
    }
    
    public void zero() {
        for (int i = 0; i < zeroedPosition.length; i++) {
            zeroedPosition[i] = getRawAxis(i);
        }
    } 

    private double applyDeadzone(double value) {
        return (Math.abs(value) > deadzone) ? value : 0;
    }

    private double clampAxis(double value) {
        return Math.signum(value) * Math.min(Math.abs(value), 1);
    }

    private double getAxisGeneric(int id) {
        return clampAxis(applyDeadzone(getRawAxis(id) - zeroedPosition[id]));
    }

    public double getYAxis() {
        return getAxisGeneric(1);
    }

    public double getXAxis() {
        return getAxisGeneric(0);
    }

    public double getRot() {
        return getAxisGeneric(2);
    }

    public boolean getButton(int id) {
        return getRawButton(id+1);
    }

    public boolean getPressed (int id) {
        return getRawButtonPressed(id+1);
    }

    public boolean getReleased (int id) {
        return getRawButtonReleased(id+1);
    }

}
