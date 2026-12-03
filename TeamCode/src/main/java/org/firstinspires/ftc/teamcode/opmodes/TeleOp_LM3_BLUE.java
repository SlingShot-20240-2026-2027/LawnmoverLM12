package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.D;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.F;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.I;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.P;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Gate;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Intake;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.globals.RobotHardware;

/*
 * TeleOp LM3 + Pinpoint + auto-aiming turret + flywheel velocity from distance (BLUE alliance).
 *
 * FIELD FRAME (inches): (0,0) = bottom-left corner, (144,144) = top-right.
 *   +X right, +Y up, heading 0 = facing +X, CCW positive.
 *
 * RELOCALIZE (A): bottom-right corner. Robot's BACK against the bottom wall, RIGHT side
 *   against the right wall, facing up the field (heading 90).
 *   The turret does not move and the flywheel uses DEFAULT_VELOCITY until A is pressed once.
 *
 * FLYWHEEL REGRESSION (fit to 8 measured shots, 38 - 93 in):
 *   velocity (tps) = VEL_INTERCEPT + VEL_SLOPE * distance      R^2 = 0.97, typical error ~20-25 tps
 *   Robot X/Y were tested as extra inputs but made predictions worse, so it uses distance only.
 *
 * TURRET MATH:
 *   theta        = atan2(yT - yR, xT - xR)   field angle from robot to target
 *   thetaTurret  = theta - thetaRobot        angle the turret must turn, relative to robot front
 *   servo pos    = CENTER - thetaTurret * |CENTER - BACK| / 180
 *
 * CONTROLS (gamepad1)
 *   Left stick     drive / strafe          Right stick X   turn
 *   RT (hold)      shoot (gate open)
 *   RB             intake + transfer on/off
 *   D-pad down     reverse intake + transfer (hold)
 *   D-pad L / R    flywheel trim -/+ VELOCITY_TRIM_STEP (in case shots are short/long)
 *   A              relocalize in bottom-right corner
 *   B (hold)       turret straight forward (for checking alignment)
 *   (LB deployable toggle - commented out, not attached)
 */
@Config
@TeleOp(name = "TeleOp LM3_BLUE")
public class TeleOp_LM3_BLUE extends OpMode {

    // ===================== FIELD / PINPOINT (inches) =====================
    public static double FIELD_SIZE = 144;

    public static double ROBOT_LENGTH = 18.0;   // front-to-back
    public static double ROBOT_WIDTH  = 18.0;   // side-to-side

    // Bottom-right corner pose: back on bottom wall, right side on right wall, facing +Y
    public static double CORNER_HEADING = 90.0;  // degrees

    // Blue hive cells
    public static double BLUE_HIVE_TOP_X    = 87.5;
    public static double BLUE_HIVE_TOP_Y    = 84.25;
    public static double BLUE_HIVE_BOTTOM_X = 87.5;
    public static double BLUE_HIVE_BOTTOM_Y = 57.25;

    public static double X_POD_OFFSET = 2.014597644956093;
    public static double Y_POD_OFFSET = -5.210694440706509;

    // ===================== FLYWHEEL =====================
    // Linear regression from the measured shots: velocity = INTERCEPT + SLOPE * distance
    public static double VEL_INTERCEPT = 1125.02;
    public static double VEL_SLOPE     = 6.4219;

    // Never command outside this range (the data covers ~1370 - 1715 tps)
    public static double MIN_VELOCITY = 1300;
    public static double MAX_VELOCITY = 1800;

    // Used before the robot is localized (same as the old fixed value)
    public static double DEFAULT_VELOCITY = 1420;

    public static double VELOCITY_TRIM_STEP = 10;   // tps per D-pad L/R press

    // ===================== TURRET =====================
    public static double TURRET_CENTER_POS = 0.65;   // turret facing straight ahead
    public static double TURRET_BACK_POS   = 0.27;   // turret facing backward, reached by turning LEFT

    public static double SERVO_MIN_POS = 0.145;   // furthest LEFT
    public static double SERVO_MAX_POS = 0.775;   // furthest RIGHT

    public static boolean SERVO2_MIRRORED = false;
    public static boolean SERVO3_MIRRORED = false;

    public static double TURRET_OFFSET_FORWARD = 0.0;
    public static double TURRET_OFFSET_LEFT    = 0.0;

    // ===================== HARDWARE =====================
    private RobotHardware robot;
    private Drivetrain drivetrain;
    private DcMotorEx shooter1, shooter2;
    private Gate gate;
    private Intake intake;
    private Subsystem[] subsystems;
    private DcMotor transfer;
    // private Servo deployable;   // not attached yet
    private Servo turretServo1, turretServo2, turretServo3;
    private GoBildaPinpointDriver pinpoint;
    private Telemetry dash;

    // ===================== STATE =====================
    public double distance = 0.0;

    private boolean lastRB = false, running = false;   // RB = intake toggle
    // private boolean lastLB = false, atZero = false;  // deployable (not attached)
    private boolean lastA = false;                       // A = relocalize
    private boolean lastDpadLeft = false, lastDpadRight = false;

    private boolean localized = false;
    private double robotX, robotY, robotHeading;
    private double hiveX, hiveY;
    private boolean hiveTopHalf;

    private double targetFieldAngle, turretAngle, turretCommand, servoPos;
    private boolean outOfRange;

    private double velocityTrim = 0;
    private double targetVelocity = 0;

    // -------- VOLTAGE COMPENSATION (kept from LM3, telemetry only) --------
    private static final double NOMINAL_VOLTAGE = 10.51;
    private double currentVoltage, compensatedF, compensatedP;

    public double getBatteryVoltage() {
        double result = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) result = Math.min(result, voltage);
        }
        return result;
    }

    @Override
    public void init() {
        dash = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = RobotHardware.getInstance(this);

        drivetrain = new Drivetrain(robot);

        // ---- Flywheels ----
        shooter1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        shooter1.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter2 = hardwareMap.get(DcMotorEx.class, "flywheel2");
        shooter2.setDirection(DcMotorSimple.Direction.FORWARD);

        currentVoltage = getBatteryVoltage();
        compensatedP = P * (NOMINAL_VOLTAGE / currentVoltage);
        compensatedF = F * (NOMINAL_VOLTAGE / currentVoltage);

        // Same as LM3: only flywheel 2 gets velocity mode + PIDF.
        // (Putting both in velocity mode made one run at full power - its encoder reads ~0.)
        PIDFCoefficients pidf = new PIDFCoefficients(P, I, D, F);
        shooter2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        // ---- Subsystems ----
        gate = new Gate(robot);
        intake = new Intake(robot);
        subsystems = new Subsystem[]{drivetrain, gate, intake};
        for (Subsystem s : subsystems) s.init();

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        // deployable = hardwareMap.get(Servo.class, "deployable");   // not attached yet
        // deployable.setPosition(0);

        // ---- Turret (no setPosition - it doesn't move until A is pressed) ----
        turretServo1 = hardwareMap.get(Servo.class, "1");  // <-- match your config names
        turretServo2 = hardwareMap.get(Servo.class, "2");
        turretServo3 = hardwareMap.get(Servo.class, "3");

        // ---- Pinpoint ----
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(X_POD_OFFSET, Y_POD_OFFSET, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();   // keep the robot still during init!
        relocalizeCorner();

        dash.addLine("Ready. Square up in the bottom-right corner and press A to relocalize.");
        dash.update();
    }

    @Override
    public void loop() {
        // ---------- Pose ----------
        pinpoint.update();

        boolean a = gamepad1.a;
        if (a && !lastA) {
            relocalizeCorner();
            pinpoint.update();
            localized = true;
            gamepad1.rumble(200);
        }
        lastA = a;

        updatePoseAndTarget();

        // ---------- Turret ----------
        if (localized) {
            if (gamepad1.b) setTurretServos(TURRET_CENTER_POS);   // straight forward
            else aimTurret();
        }

        // ---------- Flywheel (always runs) ----------
        boolean dl = gamepad1.dpad_left, dr = gamepad1.dpad_right;
        if (dl && !lastDpadLeft)  velocityTrim -= VELOCITY_TRIM_STEP;
        if (dr && !lastDpadRight) velocityTrim += VELOCITY_TRIM_STEP;
        lastDpadLeft = dl;
        lastDpadRight = dr;

        double baseVelocity = localized ? velocityFromDistance(distance) : DEFAULT_VELOCITY;
        targetVelocity = Range.clip(baseVelocity + velocityTrim, MIN_VELOCITY, MAX_VELOCITY);
        shooter1.setVelocity(targetVelocity);
        shooter2.setVelocity(targetVelocity);

        // ---------- Gate: open only while RT is held ----------
        boolean shootHeld = gamepad1.right_trigger > 0.5;
        if (shootHeld) gate.open();
        else gate.close();

        // ---------- Deployable: LB toggles (not attached yet) ----------
        // boolean lb = gamepad1.left_bumper;
        // if (lb && !lastLB) {
        //     atZero = !atZero;
        //     deployable.setPosition(atZero ? 1 : 0);
        // }
        // lastLB = lb;

        // ---------- Drive: left stick translates, right stick turns ----------
        drivetrain.drive(
                gamepad1.left_stick_x,
                -gamepad1.left_stick_y,
                gamepad1.right_stick_x
        );

        // ---------- Intake + transfer: RB toggles, D-pad down reverses while held ----------
        boolean rb = gamepad1.right_bumper;
        if (rb && !lastRB) running = !running;
        lastRB = rb;

        if (gamepad1.dpad_down) {
            intake.out();
            transfer.setPower(-1);
        } else if (running) {
            intake.in();
            transfer.setPower(1);
        } else {
            intake.idle();
            transfer.setPower(0);
        }

        intake.update();
        for (Subsystem s : subsystems) s.update();

        // ---------- Telemetry ----------
        if (!localized) dash.addLine("NOT LOCALIZED - square up in the bottom-right corner and press A");
        dash.addData("Distance to hive (in)", "%.1f  (%s cell)", distance, hiveTopHalf ? "TOP" : "BOTTOM");
        dash.addData("Pose (x, y, heading)", "%.1f, %.1f, %.1f", robotX, robotY, robotHeading);
        dash.addData("Flywheel target (tps)", "%.0f  (trim %+.0f)", targetVelocity, velocityTrim);
        dash.addData("Flywheel 1 / 2 (tps)", "%.0f / %.0f", shooter1.getVelocity(), shooter2.getVelocity());
        dash.addData("Turret angle wanted / cmd", "%.1f / %.1f%s", turretAngle, turretCommand,
                outOfRange ? "  ** OUT OF RANGE **" : "");
        dash.addData("Turret servo pos", "%.3f", servoPos);
        dash.addData("Intake", gamepad1.dpad_down ? "REVERSE" : (running ? "ON" : "OFF"));
        dash.addData("Voltage", "%.2f", getBatteryVoltage());
        dash.addData("Compensated P / F", "%.2f / %.2f", compensatedP, compensatedF);
        dash.addData("Pinpoint status", pinpoint.getDeviceStatus());
        // Graphable in Dashboard
        dash.addData("distance", distance);
        dash.addData("targetVelocity", targetVelocity);
        dash.addData("velocity1", shooter1.getVelocity());
        dash.update();
    }

    @Override
    public void stop() {
        shooter1.setVelocity(0);
        shooter2.setVelocity(0);
        transfer.setPower(0);
    }

    // ===================== FLYWHEEL REGRESSION =====================
    private double velocityFromDistance(double d) {
        return VEL_INTERCEPT + VEL_SLOPE * d;
    }

    // ===================== TURRET =====================
    private void aimTurret() {
        double h = Math.toRadians(robotHeading);
        double turretX = robotX + TURRET_OFFSET_FORWARD * Math.cos(h) - TURRET_OFFSET_LEFT * Math.sin(h);
        double turretY = robotY + TURRET_OFFSET_FORWARD * Math.sin(h) + TURRET_OFFSET_LEFT * Math.cos(h);

        targetFieldAngle = Math.toDegrees(Math.atan2(hiveY - turretY, hiveX - turretX));
        turretAngle = wrapDeg(targetFieldAngle - robotHeading);

        double posPerDeg = Math.abs(TURRET_CENTER_POS - TURRET_BACK_POS) / 180.0;
        double max =  (TURRET_CENTER_POS - SERVO_MIN_POS) / posPerDeg;   // furthest left (+)
        double min = -(SERVO_MAX_POS - TURRET_CENTER_POS) / posPerDeg;   // furthest right (-)

        // Go the long way around to the left if that's the only way to reach it
        double angle = turretAngle;
        if (angle < min && angle + 360.0 <= max) angle += 360.0;
        else if (angle > max && angle - 360.0 >= min) angle -= 360.0;

        outOfRange = angle < min || angle > max;
        if (outOfRange) {
            double toMin = Math.abs(wrapDeg(angle - min));
            double toMax = Math.abs(wrapDeg(angle - max));
            angle = toMin <= toMax ? min : max;
        }
        turretCommand = angle;

        setTurretServos(TURRET_CENTER_POS - turretCommand * posPerDeg);
    }

    private void setTurretServos(double pos) {
        servoPos = Range.clip(pos, SERVO_MIN_POS, SERVO_MAX_POS);
        turretServo1.setPosition(servoPos);
        turretServo2.setPosition(SERVO2_MIRRORED ? 1.0 - servoPos : servoPos);
        turretServo3.setPosition(SERVO3_MIRRORED ? 1.0 - servoPos : servoPos);
    }

    private static double wrapDeg(double a) {
        while (a > 180.0)   a -= 360.0;
        while (a <= -180.0) a += 360.0;
        return a;
    }

    // ===================== POSE / TARGET =====================
    private void updatePoseAndTarget() {
        Pose2D pose = pinpoint.getPosition();
        robotX = pose.getX(DistanceUnit.INCH);
        robotY = pose.getY(DistanceUnit.INCH);
        robotHeading = wrapDeg(pose.getHeading(AngleUnit.DEGREES));

        hiveTopHalf = robotY > FIELD_SIZE / 2.0;
        hiveX = hiveTopHalf ? BLUE_HIVE_TOP_X : BLUE_HIVE_BOTTOM_X;
        hiveY = hiveTopHalf ? BLUE_HIVE_TOP_Y : BLUE_HIVE_BOTTOM_Y;
        distance = Math.hypot(hiveX - robotX, hiveY - robotY);
    }

    private void relocalizeCorner() {
        double cornerX = FIELD_SIZE - ROBOT_WIDTH / 2.0;
        double cornerY = ROBOT_LENGTH / 2.0;
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH, cornerX, cornerY,
                AngleUnit.DEGREES, CORNER_HEADING));
    }
}