package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.GateSensor;
import org.firstinspires.ftc.teamcode.subsystems.PIDF;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Collectors;

@TeleOp(name = "basic_TeleOp")
public class basicTeleOp extends OpMode {
    private final PoseFactory p = PoseFactory.degrees();
    // constants
    private final double OFF = 0;
    private final double RED = 0.278;
    private final double BLUE = 0.611;
    private final double YELLOW = 0.388;
    private final double ON = 1;
    private final double INTAKEPOWER = 1;
    private final double MOTORTICKSPERORTATION = 28;
    private final double TICKS_PER_TURRET_ROTATION = 1436;
    private double shootingRPM = 3225;
    private final double armDownPos = 0.41;
    private final double armUpPos = 0;
    private final double trasferServoSpeed = 1;
    private final double startX = 0;
    private final double startY = 0; // TODO: get real value (around -53)

    // config
    private final double distInThreshold = 10; // TODO: get real value
    private final double distOutThreshold = 10; // TODO: get real value
    private final double lowerTurretLimit = -100;
    private final double upperTurretLimit = 100;

    // device setup
    private PIDF flywheelPidf;
    private PIDF turretBasePid;
    private DcMotorEx rightFront = null;
    private DcMotor leftFront = null;
    private DcMotor rightBack = null;
    private DcMotor leftBack = null;
    private DcMotor intake = null;
    private DcMotorEx turretFlywheel = null;
    private IMU imu = null;
    private CRServo turretBase = null;
    private Servo rightFlowerIntake = null;
    private Servo leftFlowerIntake = null;
    private CRServo rightTransferServo = null;
    private CRServo leftTransferServo = null;
    private GateSensor distIn;
    private GateSensor distOut;
    private VoltageSensor voltageSensor = null;
    private List<Servo> leds = new ArrayList<>();
    private List<Double> elements = new ArrayList<>();
    private List<GateSensor> distanceSensors = new ArrayList<>();
    private Follower follower;

    // starting values
    private List<Double> closest = new ArrayList<>();
    private double xTarget = 0;
    private double yTarget = 1;
    private Map<Double, List<Double>> points = new HashMap<>();
    private List<Double> RPMs = new ArrayList<>();
    private List<Double> motorPowers = new ArrayList<>();
    private List<Double> voltages = new ArrayList<>();
    private List<Double> targetRPMs = new ArrayList<>();
    private List<Double> currentAngles = new ArrayList<>();
    private List<Double> servoPowers = new ArrayList<>();
    private List<Double> targetAngles = new ArrayList<>();
    private List<Double> robotXPositions = new ArrayList<>();
    private List<Double> robotYPositions = new ArrayList<>();
    private List<Double> robotHeadings = new ArrayList<>();
    private List<Double> headings = new ArrayList<>();
    private List<Double> intakeRPMs = new ArrayList<>();
    private List<Double> intakePowers = new ArrayList<>();
    private List<Double> leftFlowerPositions = new ArrayList<>();
    private List<Double> rightFlowerPositions = new ArrayList<>();
    private List<Double> times = new ArrayList<>();
    private List<List<Double>> data = new ArrayList<>();
    private boolean lastAPress = false;
    private double targetRPM = 0;
    private double targetTicksPerMs = 0;
    private double currentSecond = 0;
    private double startingTime = (double) System.nanoTime() / 1_000_000_000;
    private double lastTime = System.nanoTime();
    private double currentTime = System.nanoTime();
    private double motorCurrentTicksPerMs = 0;
    private double motorCurrentRPM = 0;
    private double turretCurrentAngle = 0;
    private double turretLastAngle = 0;
    private double turretTargetAngle = 0;
    private int startServoTicks = 0;
    private boolean flywheelPidfEnabled = false;
    private double iterations = 0;
    private String formattedTime = null;
    private double stuckTime = 0;
    private double stuckRefAngle = 0;

    public List<Double> getClosestPoint(double value) {
        List<Double> xValues = new ArrayList<>(points.keySet());
        if (xValues.isEmpty()) {
            throw new IllegalArgumentException("List cannot be empty");
        }

        double closest = xValues.get(0);
        double minDiff = Math.abs((long) closest - value); // Use long to prevent int overflow

        for (double num : xValues) {
            double diff = Math.abs(num - value);
            if (diff < minDiff) {
                minDiff = diff;
                closest = num;
            }
        }
        return points.get(closest);
    }

    private void saveLog() {
        StringBuilder dataString = new StringBuilder();

        // make data string
        for (List<Double> point : data) {
            dataString.append("\n").append(point.stream()
                    .map(String::valueOf)
                    .collect(Collectors.joining(",")));
        }

        fileUtil.overwriteFromIndex(dataString.toString(), 0);
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(p.of(startX, startY, 90));
        follower.update();
        // make motors
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        intake = hardwareMap.get(DcMotor.class, "intake");
        turretFlywheel = hardwareMap.get(DcMotorEx.class, "flywheel");

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretFlywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretFlywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);

        // data collection stuffs remember that we get this data every run of loop
        data.add(times);
        data.add(RPMs);
        data.add(motorPowers);
        data.add(targetRPMs);
        data.add(currentAngles);
        data.add(servoPowers);
        data.add(targetAngles);
        data.add(robotXPositions);
        data.add(robotYPositions);
        data.add(robotHeadings);
        data.add(headings);
        data.add(intakeRPMs);
        data.add(intakePowers);
        data.add(rightFlowerPositions);
        data.add(leftFlowerPositions);
        data.add(voltages);
        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        SimpleDateFormat formatter = new SimpleDateFormat("yyyy-MM-dd HH-mm-ss", Locale.US); // DO NOT USE COLONS IN THIS
        formattedTime = formatter.format(new Date());
        fileUtil.init(hardwareMap.appContext, "log " + formattedTime);

        startServoTicks = rightFront.getCurrentPosition();

        // IMU
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                // Note: if these values are incorrect, then the IMU
                // will return an inaccurate heading
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(parameters);
        imu.resetYaw();

        // make servos
        turretBase = hardwareMap.get(CRServo.class, "turretBase");
        turretBase.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFlowerIntake = hardwareMap.get(Servo.class, "rightFlowerIntake");
        leftFlowerIntake = hardwareMap.get(Servo.class, "leftFlowerIntake");
        rightTransferServo = hardwareMap.get(CRServo.class, "rightTransferServo");
        leftTransferServo = hardwareMap.get(CRServo.class, "leftTransferServo");

        // make sensors
//        distIn = new GateSensor(hardwareMap, "distIn", distInThreshold, true);
//        distOut = new GateSensor(hardwareMap,"distOut", distOutThreshold, false);
//        distanceSensors.add(distIn);
//        distanceSensors.add(distOut);

        // make PIDFs
        // make flywheel PIDF
        double p = 0.0011;
        double i = 0;
        double d = 0;
        double f = 0.0002002;
        flywheelPidf = new PIDF(p, i, d, f);

        // make turret angle PID
        p = 0.008;
        i = 0;
        d = 0.0003;
        turretBasePid = new PIDF(p, i, d);

        // make hive centers
        // TODO: add real values
        double leftHiveX = 12, leftHiveY = 0;
        double rightHiveX = -12, rightHiveY = 0;

        points.put(leftHiveX, List.of(leftHiveX, leftHiveY));
        points.put(rightHiveX, List.of(rightHiveX, rightHiveY));


//        // make LED's
//        leds.add(hardwareMap.get(Servo.class, "led1"));
//        leds.add(hardwareMap.get(Servo.class, "led2"));
//        leds.add(hardwareMap.get(Servo.class, "led3"));
//        leds.add(hardwareMap.get(Servo.class, "led4"));

        try {
            telemetry.addData("Log path", fileUtil.getFilePath());
        } catch (Exception e) {
            telemetry.addData("LOG ERROR", e.toString());
        }
        telemetry.update();
    }

    @Override
    public void loop() {
        // element counting with funny class
//        for (GateSensor distSen : distanceSensors) {
//            int data = distSen.getData();
//            if (data == 1) {
//                elements.add(distSen.getColor());
//            } else if (data == -1) {
//                if (!elements.isEmpty()) {
//                    elements.remove(0);
//                }
//            }
//        }

        // led color setting
//        for (Servo led : leds) {
//            led.setPosition(OFF);
//        }
//
//        int i = 0;
//        for (double elementColor : elements) {
//            leds.get(i).setPosition(elementColor);
//            i++;
//        }

        // element check
//        if (elements.size() == 4) {
//            intake.setPower(OFF);
////            flowerIntake1.setPosition(armUpPos);
////            flowerIntake2.setPosition(armUpPos);
//        } else if (elements.size() > 4) {
//            // TODO: launch excess
//            targetRPM = shootingRPM;
//        }

        // reset IMU
        if (gamepad1.options)
        {
            imu.resetYaw();
        }

        follower.update();
        Pose pose = follower.pose();

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        // Get the IMU angle to counteract it
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // Rotate the movement direction counter to the bot's rotation
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        rotX = rotX * 1.1;  // Counteract imperfect strafing

        // Denominator is the largest motor power (absolute value) or 1
        // This ensures all the powers maintain the same ratio,
        // but only if at least one is out of the range [-1, 1]
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        double frontLeftPower = (rotY + rotX + rx) / denominator;
        double backLeftPower = (rotY - rotX + rx) / denominator;
        double frontRightPower = (rotY - rotX - rx) / denominator;
        double backRightPower = (rotY + rotX - rx) / denominator;

        // Start the drive
        leftFront.setPower(frontLeftPower);
        leftBack.setPower(backLeftPower);
        rightFront.setPower(frontRightPower);
        rightBack.setPower(backRightPower);

        // Print pose to telemetry
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", Math.toDegrees(pose.heading()));

        // button mapping
        // on press toggle power levels
        if (lastAPress != gamepad2.a) {
            if (gamepad2.a) {
                if (intake.getPower() == 0) {
                    intake.setPower(INTAKEPOWER);
                } else {
                    intake.setPower(OFF);
                }
            }
            lastAPress = gamepad2.a;
        }

        // other inputs
        if (gamepad2.right_bumper) {
            targetRPM = shootingRPM;
            flywheelPidfEnabled = true;
        } else if (gamepad2.y) {
            rightTransferServo.setPower(trasferServoSpeed);
            leftTransferServo.setPower(-trasferServoSpeed);
        } else if (gamepad2.left_bumper) {
            flywheelPidfEnabled = false;
            targetRPM = 0;
        } else if (gamepad2.dpad_down) {
            rightFlowerIntake.setPosition(armDownPos);
            leftFlowerIntake.setPosition(armDownPos);
        } else if (gamepad2.dpad_up) {
            rightFlowerIntake.setPosition(armUpPos);
            leftFlowerIntake.setPosition(armUpPos);
        } else if (gamepad2.right_trigger_pressed) {
            xTarget = 1;
            yTarget = 1;
        } else if (gamepad2.left_trigger_pressed) {
            xTarget = -1;
            yTarget = 1;
        } else if (gamepad2.dpad_right) {
            xTarget = 0;
            yTarget = 1;
        } else if (gamepad2.b) {
            intake.setPower(-INTAKEPOWER);
        } else if (!gamepad2.y) {
            rightTransferServo.setPower(OFF);
            leftTransferServo.setPower(OFF);
        } // DO NOT PUT ANY LOGIC BELOW THIS, IT WILL NOT RUN

//        turretTargetAngle -= gamepad2.right_stick_y / 2;

        turretBase.setPower(-0.5 * gamepad2.right_stick_y);

        targetRPM += -1 * gamepad2.left_stick_y;

        // tick PIDF
        closest = getClosestPoint(pose.x()); // get closest hive position based on X position
        double goalX = xTarget; // TODO: replace with closest.get(0)
        double goalY = yTarget; // TODO: replace with closest.get(1)

        telemetry.addData("closest gaol x", goalX);
        telemetry.addData("closest gaol y", goalY);

        double robotHeading = pose.heading();

        double angleToTarget = Math.atan2(
                goalY - pose.y(),
                goalX - pose.x()
        );

        turretTargetAngle = angleToTarget - robotHeading;

        turretTargetAngle = Math.atan2(
                Math.sin(turretTargetAngle),
                Math.cos(turretTargetAngle)
        );

        turretTargetAngle = Math.toDegrees(turretTargetAngle);
        turretTargetAngle = Math.max(lowerTurretLimit, Math.min(upperTurretLimit, turretTargetAngle));

        telemetry.addData("target angle", turretTargetAngle);

        currentTime = System.nanoTime(); // the millisecond version is inaccurate for some reason, so we use nanoseconds
        double dt = (currentTime - lastTime) / 1_000_000_000; // nanoseconds -> seconds
        dt = Math.max(0.000001, dt); // avoid division by 0

        motorCurrentRPM = turretFlywheel.getVelocity() / MOTORTICKSPERORTATION * 60.0;
        telemetry.addData("current RPM", motorCurrentRPM);
        int currentTicks = rightFront.getCurrentPosition() - startServoTicks;
        turretCurrentAngle = (currentTicks / TICKS_PER_TURRET_ROTATION) * 360.0;
        telemetry.addData("current angle", turretCurrentAngle);

        double error = turretTargetAngle - turretCurrentAngle;
        double pidPower = turretBasePid.tick(turretTargetAngle, turretCurrentAngle, dt);
        double servoPower = 0;

        if (Math.abs(gamepad2.right_stick_y) > 0.05) {
            servoPower = -0.5 * gamepad2.right_stick_y;
        } else if (Math.abs(error) > 3.0) {
            // apply a boost if the turret gets stuck
            if (Math.abs(turretCurrentAngle - stuckRefAngle) > 1.0) {
                stuckRefAngle = turretCurrentAngle;   // it's moving, reset
                stuckTime = 0;
            } else {
                stuckTime += dt;
            }
            double boost = Math.min(0.35, Math.max(0, stuckTime - 0.2));  // ramps up 0.35 over ~0.55 s
            // add boost and striction constant
            servoPower = pidPower + (0.19 + boost) * Math.signum(error);
        } else {
            stuckRefAngle = turretCurrentAngle;
            stuckTime = 0;
        }

        servoPower = Math.max(-ON, Math.min(ON, servoPower));
        if ((turretCurrentAngle >= upperTurretLimit && servoPower > 0)
                || (turretCurrentAngle <= lowerTurretLimit && servoPower < 0)) {
            servoPower = 0;
        }
        turretBase.setPower(servoPower);

        double temp = 0;
        double motorPower = 0;
        if (flywheelPidfEnabled) {
            temp = targetRPM;
            motorPower = flywheelPidf.tick(targetRPM, motorCurrentRPM, dt);
            motorPower = motorPower + 0.1 * (13 - voltageSensor.getVoltage());
            telemetry.addData("attempted power", motorPower);
            motorPower = Math.max(OFF, Math.min(ON, motorPower));
            turretFlywheel.setPower(motorPower);
            telemetry.addData("target RPM", targetRPM);
            telemetry.addData("current power", motorPower);
        } else {
            turretFlywheel.setPower(OFF);
        }

        if (iterations % 3 == 0) {
            RPMs.add(motorCurrentRPM);
            motorPowers.add(motorPower);
            voltages.add(voltageSensor.getVoltage());
            targetRPMs.add(targetRPM);
            currentAngles.add(turretCurrentAngle);
            servoPowers.add(servoPower);
            targetAngles.add(turretTargetAngle);
            robotXPositions.add(pose.x());
            robotYPositions.add(pose.y());
            robotHeadings.add(Math.toDegrees(robotHeading));
            headings.add(Math.toDegrees(pose.heading()));
            intakePowers.add(intake.getPower());
            rightFlowerPositions.add(rightFlowerIntake.getPosition());
            leftFlowerPositions.add(leftFlowerIntake.getPosition());
            currentSecond = currentTime / 1_000_000_000 - startingTime;
            times.add(currentSecond);
        }

        if (iterations % 150 == 0) saveLog();

        telemetry.addData("samples", times.size());
        telemetry.addData("current second", currentSecond);

        lastTime = currentTime;
        iterations++;
        targetRPM = temp;
        telemetry.update();
    }

    @Override
    public void stop() {
        saveLog();
    }
}