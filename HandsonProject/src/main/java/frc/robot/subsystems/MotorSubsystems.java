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

public class MotorSubsystems extends SubsystemBase {
    private final SparkMax motor = new SparkMax(1, MotorType.kBrushless);

    private static final double FORWARD_SPEED = 0.5;
    private static final double REVERSE_SPEED = -0.5;
    public MotorSubsystems() {
    SparkMaxConfig config = new SparkMaxConfig();
        config
            .inverted(false)          // Set to true if forward spins the wrong way
            .idleMode(IdleMode.kBrake) // kBrake resists motion when stopped; kCoast lets it spin freely
            .smartCurrentLimit(40);   // Good safety default (40A for NEO, ~20A for NEO 550)

        motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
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

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Motor/AppliedOutput", motor.getAppliedOutput());
        SmartDashboard.putNumber("Motor/SetSpeed", motor.get());
        SmartDashboard.putNumber("Motor/VelocityRPM", motor.getEncoder().getVelocity());
    }
}
