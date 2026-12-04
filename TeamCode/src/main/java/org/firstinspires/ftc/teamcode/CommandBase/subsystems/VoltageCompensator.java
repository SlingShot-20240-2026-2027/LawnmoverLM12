package org.firstinspires.ftc.teamcode.CommandBase.subsystems;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.F;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.NOMINAL_VOLTAGE;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.P;

import org.firstinspires.ftc.teamcode.globals.RobotHardware;

/*
 * Scales the shooter P and F (tuned at NOMINAL_VOLTAGE) to the current battery voltage.
 * Nothing uses it automatically - call getCompensatedP() / getCompensatedF() where you want them.
 * The voltage is read once in init(); call refresh() to read it again.
 */
public class VoltageCompensator implements Subsystem {

    private final RobotHardware robot;

    private double voltage = NOMINAL_VOLTAGE;

    public VoltageCompensator(RobotHardware robotHardware) {
        this.robot = robotHardware;
    }


    @Override
    public void init() { refresh(); }

    @Override
    public void update() {}

    public void refresh() { voltage = robot.getBatteryVoltage(); }

    public double getVoltage() { return voltage; }
    public double getScale() { return NOMINAL_VOLTAGE / voltage; }

    public double getCompensatedP() { return P * getScale(); }
    public double getCompensatedF() { return F * getScale(); }
}