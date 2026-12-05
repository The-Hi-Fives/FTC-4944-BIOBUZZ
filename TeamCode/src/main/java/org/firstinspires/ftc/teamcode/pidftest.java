package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp
public class pidftest extends LinearOpMode {

    // Replace with your tuned PIDF constants
    public static double kP = 10.0;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 13.0;


    public static double TARGET_VELOCITY = 1800.0;

    @Override
    public void runOpMode() {
        // 1. Initialize motor as DcMotorEx
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");

        // 2. Set motor to run using the built-in velocity PIDF controller
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // Let flywheel coast down safely

        // 3. Apply PIDF coefficients for velocity control
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(kP, kI, kD, kF);
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        waitForStart();

        while (opModeIsActive()) {
            // 4. Check right bumper to set target velocity
            if (gamepad1.right_bumper) {
                flywheel.setVelocity(TARGET_VELOCITY);
            } else {
                flywheel.setVelocity(0);
            }

            // Optional: Display actual vs. target velocity for tuning
            telemetry.addData("Target Velocity", TARGET_VELOCITY);
            telemetry.addData("Current Velocity", flywheel.getVelocity());
            telemetry.update();
        }
    }
}
