package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.sim.SparkMaxSim;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class MotorSubsystems extends SubsystemBase {
    private final SparkMax motor = new SparkMax(1, MotorType.kBrushless);
    private final RelativeEncoder encoder = motor.getEncoder();
    private final DCMotor gearbox = DCMotor.getNEO(1);
    private final SparkMaxSim motorSim = new SparkMaxSim(motor, gearbox);
    private final DCMotorSim physicsSim = new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, 0.01, 1.0), gearbox);
    private final Field2d field = new Field2d();
    private final PIDController pid = new PIDController(0.05, 0.0, 0.05);

    private static final double FORWARD_SPEED = 0.5;
    private static final double REVERSE_SPEED = -0.5;

    public MotorSubsystems() {
        SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(false)          // Set to true if forward spins the wrong way
            .idleMode(IdleMode.kBrake) // kBrake resists motion when stopped; kCoast lets it spin freely
            .smartCurrentLimit(40);   // Good safety default (40A for NEO, ~20A for NEO 550)

        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        SmartDashboard.putData("Field", field);
    }

    public void setSpeed(double speed) {
        double clampedSpeed = MathUtil.clamp(speed, -0.5, 0.5);
        motor.set(clampedSpeed);
    }

    public void forward() {
        motor.set(FORWARD_SPEED);
    }

    public void reverse() {
        motor.set(REVERSE_SPEED);
    }

    public void stop() {
        motor.stopMotor();
    }
    public Command runForwardCommand() {
        return this.startEnd(this::forward, this::stop);
    }

    
    public Command runReverseCommand() {
        return this.startEnd(this::reverse, this::stop);
    }

    public double getPosition() {
        return encoder.getPosition();
    }

    public double getVelocity() {
        return encoder.getVelocity();
    }

    public void resetEncoder() {
        encoder.setPosition(0.0);
    }

    public void setPositionSetpoint(double targetRotations) {
        double output = pid.calculate(getPosition(), targetRotations);
        output = MathUtil.clamp(output, -0.5, 0.5);
        motor.set(output);
    }

    public Command goToPositionCommand(double targetRotations) {
        pid.setTolerance(0.05, 0.5);
        return this.run(() -> setPositionSetpoint(targetRotations))
            .until(pid::atSetpoint)
            .finallyDo(this::stop);
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Motor/AppliedOutput", motor.getAppliedOutput());
        SmartDashboard.putNumber("Motor/SetSpeed", motor.get());
        SmartDashboard.putNumber("Motor/VelocityRPM", motor.getEncoder().getVelocity());
        SmartDashboard.putNumber("Motor/Rotations", motor.getEncoder().getPosition());
        double xMeters = getPosition();
        double yMeters = 2.0;
        Rotation2d heading = Rotation2d.fromDegrees(0.0);

        Pose2d robotPose = new Pose2d(xMeters, yMeters, heading);
        field.setRobotPose(robotPose);
    }

    @Override
    public void simulationPeriodic() {
        double appliedOutput = motorSim.getAppliedOutput();
        physicsSim.setInputVoltage(appliedOutput * 12.0);
        physicsSim.update(0.02);

        if (Math.abs(appliedOutput) < 0.001) {
            // 0.85 = quick slowdown, 0.5 = very fast brake, 0.95 = slow coast
            double dampedRPM = physicsSim.getAngularVelocityRPM() * 0.85;
            physicsSim.setAngularVelocity(edu.wpi.first.math.util.Units.rotationsPerMinuteToRadiansPerSecond(dampedRPM));

            if (Math.abs(dampedRPM) < 10.0) {
            physicsSim.setAngularVelocity(0.0);
            }
        }

        // 3. Push the simulated velocity (RPM) back into the SparkMaxSim encoder
        motorSim.iterate(
            physicsSim.getAngularVelocityRPM(),
            12.0, // Simulated battery voltage
            0.02  // Time step (20 ms)
        );
    }
}
