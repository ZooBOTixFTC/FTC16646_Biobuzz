package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;

/** NECTER (top) shooter: one flywheel motor with speed control, plus the ball stopper servo. */

@Config
public class SUB_ShooterNectar extends SubsystemBase {
    // ---- Speed control gains ----
    public static double kP = 33;//50.0
    public static double kI = 0;
    public static double kD = 0.0;
    public static double kF = 15;

    public static double FEED_POWER = 1.0;   // open: spin forward to feed balls
    public static double HOLD_POWER = 0;     // closed: stopped, so balls stay put

    private static final double AT_SPEED_TOLERANCE_RPM = 50;
    private final DcMotorEx motor;
    private final CRServo stopper;
    private boolean enabled = false;
    private double targetRpm = 0;
    private OpMode m_opMode;

    public SUB_ShooterNectar(OpMode p_opMode) {
        motor = p_opMode.hardwareMap.get(DcMotorEx.class, "shooterNectarMotor");
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setVelocityPIDFCoefficients(kP, kI, kD, kF);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        stopper = p_opMode.hardwareMap.get(CRServo.class, "stopperNectarServo");
        stopper.setDirection(DcMotorSimple.Direction.REVERSE);   // use FORWARD if it turns the wrong way
        setStopperClosed();

        m_opMode = p_opMode;
    }

    @Override
    public void periodic() {
        if (motor == null) return;

        motor.setVelocity(targetRpm);

        m_opMode.telemetry.addData("Necter Target RPM", "%.0f", targetRpm);
        m_opMode.telemetry.addData("Necter Actual RPM", "%.0f", getRpm());
        m_opMode.telemetry.addData("Necter At Speed", atSpeed());
    }

    /** Spin up to the speed in Constants.ShooterConstants.NECTAR_TARGET_VELOCITY. */
    public void spinUp() {
        start(Constants.ShooterConstants.NECTAR_TARGET_VELOCITY);
    }

    public void start(double rpm) {
        targetRpm = rpm;
        enabled = true;
    }

    public void stop() {
        enabled = false;
        targetRpm = 0;
    }

    public double getRpm() {
        return motor.getVelocity();
    }

    public boolean atSpeed() {
        return enabled && Math.abs(targetRpm - getRpm()) <= AT_SPEED_TOLERANCE_RPM;
    }

    // ---- Stopper ----

    public void setStopperClosed() {
        stopper.setPower(HOLD_POWER);
    }

    public void setStopperOpen() {
        stopper.setPower(FEED_POWER);
    }
}