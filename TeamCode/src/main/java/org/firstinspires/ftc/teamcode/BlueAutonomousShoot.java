package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@Autonomous(name = "BlueAutonomousShoot")
public class BlueAutonomousShoot extends LinearOpMode {

    //Declaring Starting Positions
    double startX = 0;
    double startY = 0;
    double startAngle = 0;

    //Declaring The Drivetrain Motors
    DcMotorEx frontLeft;
    DcMotorEx frontRight;
    DcMotorEx rearLeft;
    DcMotorEx rearRight;

    //Declaring The Servo Motors
    CRServo frontLeftCR;
    CRServo frontRightCR;
    CRServo rearLeftCR;
    CRServo rearRightCR;

    //Declaring Analog Inputs
    AnalogInput frontLeftPos;
    AnalogInput frontRightPos;
    AnalogInput rearLeftPos;
    AnalogInput rearRightPos;

    //Declaring Sensors
    IMU imu;
    private final ElapsedTime runtime = new ElapsedTime();

    //Declaring Variables
    int step = 0;
    double time = runtime.seconds();

    //Mechanism Declarations
    private DcMotor intake;
    private DcMotor transfer;
    private DcMotorEx flywheel;
    double intakePower;
    double flywheelPower;
    double distance = 59;
    double transferPower = 0;

    double RPM = 2500.0;
    double xRPM = 4300.0;
    public final double MAX_RPM = 5000.0;

    //Tuning Constants
    //Proportional gain: converts degrees of error into motor rotation power [-1, 1]
    final double AIM_COEFFICIENT = 0.035;

    //Constant offset (in degrees) to compensate for camera mounting position or shooter bias
    //Positive shifts the aim point to the right; negative shifts it to the left
    final double BEARING_OFFSET_DEG = -2.0;

    //Tolerance (in degrees) for setting isAimed = true
    final double AIM_TOLERANCE_DEG = 5.0;

    //Control & State Variables
    boolean redAllianceTarget = false;
    boolean isAimed = false;
    double aimRotation = 0.0; // Range [-1, 1], positive = Clockwise (CW)
    boolean aim = false;

    @Override
    public void runOpMode() throws InterruptedException {
        //Instructions that run once upon initialization go here

        //Mapping the drivetrain motors to their ports
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeftMotor");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRightMotor");
        rearLeft = hardwareMap.get(DcMotorEx.class, "rearLeftMotor");
        rearRight = hardwareMap.get(DcMotorEx.class, "rearRightMotor");

        //Setting the default direction for each motor (negative b/c direction mirrored)
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        rearLeft.setDirection(DcMotor.Direction.REVERSE);
        rearRight.setDirection(DcMotor.Direction.FORWARD);

        //Setting the behavior for the motors. This way, the robot is harder to push
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rearLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rearRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        //Mapping the servos
        frontLeftCR = hardwareMap.get(CRServo.class, "frontLeftCR");
        frontRightCR = hardwareMap.get(CRServo.class, "frontRightCR");
        rearLeftCR = hardwareMap.get(CRServo.class, "rearLeftCR");
        rearRightCR = hardwareMap.get(CRServo.class, "rearRightCR");

        //Mapping the analog inputs
        frontLeftPos = hardwareMap.get(AnalogInput.class, "frontLeftAnalog");
        frontRightPos = hardwareMap.get(AnalogInput.class, "frontRightAnalog");
        rearLeftPos = hardwareMap.get(AnalogInput.class, "rearLeftAnalog");
        rearRightPos = hardwareMap.get(AnalogInput.class, "rearRightAnalog");

        //IMU
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.FORWARD, RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        imu.resetYaw();

        //Reset Encoders
        frontLeft.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        frontRight.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        rearLeft.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        rearRight.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

        frontLeft.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        rearLeft.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        rearRight.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        //Initialize Pods
        SwervePod fl = new SwervePod("frontLeft", frontLeftCR, frontLeft, frontLeftPos);
        SwervePod fr = new SwervePod("frontRight", frontRightCR, frontRight, frontRightPos);
        SwervePod rl = new SwervePod("rearLeft", rearLeftCR, rearLeft, rearLeftPos);
        SwervePod rr = new SwervePod("rearRight", rearRightCR, rearRight, rearRightPos);

        SwerveDrive drive = new SwerveDrive(fl, fr, rl, rr);

        TeleOP.updateOdometry = true;
        SwervePod.saveRollover = true;
        TeleOP.resetPods = false;

        //Initialize Odometry
        Odometry odometry = new Odometry(fl, fr, rl, rr, drive, imu);
        odometry.setStartingPosition(startX, startY, startAngle);

        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        //Mechanism Initialization
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");

        intake.setDirection(DcMotor.Direction.FORWARD);
        transfer.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotor.Direction.FORWARD);

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        //Camera
        AprilTagProcessor aprilTagProcessor = new AprilTagProcessor.Builder().build();
        VisionPortal visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam"))
                .addProcessor(aprilTagProcessor)
                .build();
        //End Mechanism Initialization

        //Read logfiles
        fl.readLogFile();
        fr.readLogFile();
        rl.readLogFile();
        rr.readLogFile();

        waitForStart();

        //Autonomous Loop
        while (opModeIsActive()) {

            fl.update(); //Update pods
            fr.update();
            rl.update();
            rr.update();
            odometry.update();

            double realRPM = flywheel.getVelocity() / 28 * 60;
            boolean spunUp = Math.abs(realRPM - RPM) < 200.0;
            boolean foundTargetTag = false;

            List<AprilTagDetection> detections = aprilTagProcessor.getDetections();

            for (AprilTagDetection detection : detections) {
                //BIOBUZZ Hive tags return as AprilTagClusterDetection objects
                if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;

                    if (cluster.metadata != null) {
                        //Filter for the selected alliance (RED vs BLUE)
                        String name = cluster.metadata.name.toUpperCase();
                        boolean isCorrectAlliance = redAllianceTarget ? name.contains("RED") : name.contains("BLUE");

                        if (isCorrectAlliance) {
                            if (cluster.ftcPose != null) {
                                //Ignore the upside-down (unscorable) Hive cell on the far side
                                boolean isUpright = Math.abs(cluster.ftcPose.roll) < 90.0;

                                if (isUpright) {
                                    //Update Distance
                                    distance = cluster.ftcPose.range; // Point-to-point distance (inches)
                                    foundTargetTag = true;

                                    //Update Auto-Aim
                                    //Negate bearing so targets to the right produce positive (CW) values
                                    double rawBearingCW = -cluster.ftcPose.bearing;
                                    double error = rawBearingCW + BEARING_OFFSET_DEG;

                                    //Update isAimed regardless of whether the right stick is pressed
                                    isAimed = Math.abs(error) <= AIM_TOLERANCE_DEG;

                                    //Calculate proportional rotation only when right stick is pressed
                                    if (aim) {
                                        double rawOutput = error * AIM_COEFFICIENT;
                                        aimRotation = Math.max(-1.0, Math.min(1.0, rawOutput));
                                    }

                                    break; // Stop looping once we process our valid alliance target
                                }
                            }
                        }
                    }
                }
            }

            switch (step) {

                case 0:
                    flywheelPower = RPM / MAX_RPM;
                    intakePower = 1.0;
                    if (odometry.gotoPosition(0, 0, 0, 0.5))
                        step++;
                    time = runtime.seconds();
                    break;

                case 1: //STEP 2: Aim and Spin Up
                    //Keep aiming until locked on, OR give up after 2 seconds
                    if (!isAimed && runtime.seconds() - time <= 2) {
                        aim = true;
                        drive.drive(0, 0, aimRotation);
                    } else {
                        //Stop driving and aiming once aimed (or timed out)
                        aim = false;
                        drive.drive(0, 0, 0);

                        //Move to shooting once flywheel is ready (or if we already timed out)
                        if (spunUp || runtime.seconds() - time > 2) {
                            time = runtime.seconds(); // Reset timer specifically for shooting
                            step++;
                        }
                    }
                    break;

                case 2: // STEP 3: Feed and Shoot
                    transferPower = 0.6;

                    //Give 1 second to shoot
                    if (runtime.seconds() - time > 2.0) {
                        transferPower = 0;
                        time = runtime.seconds(); // Reset timer for the next step
                        step++;
                    }
                    break;

                case 3:
                    if (odometry.gotoPosition(0, 2, 0, 0.5))
                        step++;
                    time = runtime.seconds();
                    transferPower = 0;
                    flywheelPower = 0;
                    break;

                case 4:
                    if (odometry.gotoPosition(-3, 2, 0, 0.5))
                        step++;
                    time = runtime.seconds();
                    break;

                case 5:
                    if (odometry.gotoPosition(-3, 6, 0, 0.5))
                        step++;
                    time = runtime.seconds();
                    break;

                case 6:
                    if (odometry.gotoPosition(-4, 6, 0, 0.5))
                        step++;
                    time = runtime.seconds();
                    break;

                case 7: //Always do this last
                    drive.drive(0, 0, 0);
                    TeleOP.resetPods = true;
                    step++;
                    break;
            }

            intake.setPower(intakePower);
            transfer.setPower(transferPower);
            flywheel.setPower(flywheelPower);

            telemetry.addLine("-----AprilTag-----");
            if (redAllianceTarget) { telemetry.addLine("Alliance : Red"); }
            else { telemetry.addLine("Alliance : Blue"); }
            telemetry.addData("Ready to Shoot", spunUp && isAimed);
            telemetry.addData("Is Aimed", isAimed);
            telemetry.addData("Found Tag", foundTargetTag);
            telemetry.addData("Distance", distance);
            telemetry.addLine();

            telemetry.addLine("-----Mechanism Info-----");
            telemetry.addData("Target RPM (A)", Math.round(RPM));
            telemetry.addData("Target RPM (x)", Math.round(xRPM));
            telemetry.addData("Real RPM", (flywheel.getVelocity() / 28 * 60));
            telemetry.addLine();

            drive.update();

            telemetry.addData("Encoder Position (X, Y, Angle)", ((Math.round((odometry.getSDX()) * 1000.0) / 1000.0 + " ft, ") + (Math.round((odometry.getSDY()) * 1000.0) / 1000.0 + " ft ") + (odometry.getSDHeading() + "°")));
            telemetry.addData("IMU Heading", (odometry.getHeading() + "°"));
            telemetry.update();
        }
    }
}