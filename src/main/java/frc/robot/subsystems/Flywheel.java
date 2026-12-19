package frc.robot.subsystems;

import static frc.robot.utilities.TargetingUtils.*;
import static frc.robot.utilities.FieldUtils.*;
import static frc.robot.utilities.HardwareUtils.*;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;
import frc.robot.DashboardManager;
import frc.robot.utilities.HardwareUtils;

public class Flywheel extends SubsystemBase implements SysIdCapable {
    private final Drivetrain drivetrain;
    /** Right side of robot when facing forward. */
    private final TalonFX rightMotor = new TalonFX(20);
    /** Left side of robot when facing forward. */
    private final TalonFX leftMotor = new TalonFX(21);
    // Old m/s based: ks: 0.025659, kv: 0.33677, ka: 0.040121
    final Slot0Configs feedforwardConfig = new Slot0Configs().withKS(0.033378).withKV(0.10787).withKA(0.014195);

    private double currentVelocity = 0;
    private double targetVelocity = 0;

    // 5 seconds * 50 loops per second = 250 samples
    private final LinearFilter speedFilter = LinearFilter.movingAverage(250);
    private double averageVelocity = 0;

    private final SysIdRoutine routine = SysIdCapable.createAngularRoutine(this, rightMotor, this::setMotorVoltages);

    public Flywheel(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        setMotorInversion(InvertedValue.Clockwise_Positive, leftMotor);
        setMotorInversion(InvertedValue.CounterClockwise_Positive, rightMotor);
        applyGearRatio(1, leftMotor, rightMotor);
        applyFeedforward(feedforwardConfig, leftMotor, rightMotor);
        setNeutralMode(NeutralModeValue.Coast, leftMotor, rightMotor);
        // @formatter:off
        DashboardManager.setupFlywheel(
            () -> currentVelocity,
            () -> targetVelocity,
            () -> averageVelocity,
            () -> 0); // Voltage can be gotten with: rightLeadMotor.getMotorVoltage().getValueAsDouble()
        // @formatter:on
    }

    @Override
    public void periodic() {
        currentVelocity = getVelocity();
        averageVelocity = speedFilter.calculate(currentVelocity);
    }

    /** Sets both flywheel motors to the specified voltage. */
    private void setMotorVoltages(double volts) {
        leftMotor.setVoltage(volts);
        rightMotor.setVoltage(volts);
    }

    /** Spins flywheel at specified velocity. */
    public void setVelocity(double targetFlywheelVelocity) {
        HardwareUtils.setVelocity(targetVelocity = targetFlywheelVelocity, leftMotor, rightMotor);
    }

    public void stop() {
        setMotorVoltages(0);
    }

    /** @return revolutions per second */
    public double getVelocity() {
        return rightMotor.getVelocity().getValueAsDouble();
    }

    @Override
    public SysIdRoutine getSysIdRoutine() {
        return routine;
    }

    public Command runTowardsHubCommand() {
        return runEnd(this::runTowardsHub, this::stop);
    }

    public Command runTowardsHomeCommand() {
        return runEnd(this::runTowardsHome, this::stop);
    }

    /** Reads the "Flywheel Test Voltage" from SmartDashboard and applies it continuously. */
    public Command tunableFlywheelVoltageCommand() {
        return runEnd(() -> {
            double targetVoltage = DashboardManager.getFlywheelTestVoltage();
            setMotorVoltages(targetVoltage);
        }, this::stop);
    }

    public Command tunableFlywheelSpeedCommand() {
        return runEnd(() -> {
            setVelocity(SmartDashboard.getNumber("Tunable Flywheel Speed", 0));
        }, this::stop);
    }

    public Command fullReverse() {
        return startEnd(() -> setMotorVoltages(-12), this::stop).withName("Reverse Flywheel");
    }

    public boolean isUpToSpeed() {
        if (targetVelocity == 0) return false;
        return currentVelocity > targetVelocity * 0.9;
    }

    /** Spins flywheel at speed to shoot into hub based on distance to hub. */
    public void runTowardsHub() {
        // var shotSolution =
        //     ShootingCalculator.calculate(drivetrain, getHubPosition(), Constants.HUB_FLYWHEEL_SPEEDS_MAP);
        // targetFlywheelSpeed = shotSolution.flywheelSpeed();
        var speed = Constants.HUB_FLYWHEEL_SPEEDS_MAP.get(getTargetDistance(drivetrain, getHubPosition()))
            * DashboardManager.getFlywheelSpeedMultiplier();
        setVelocity(speed);
    }

    /** Spins flywheel at speed to shoot into home area (NOT into hub) based on distance to home target. */
    public void runTowardsHome() {
        // var shotSolution =
        //     ShootingCalculator.calculate(drivetrain, getHomeTarget(drivetrain), Constants.HOME_FLYWHEEL_SPEEDS_MAP);
        // var speed = shotSolution.flywheelSpeed();
        var speed = Constants.HOME_FLYWHEEL_SPEEDS_MAP.get(getTargetDistance(drivetrain, getHomeTarget(drivetrain)))
            * DashboardManager.getHomeFlywheelSpeedMultiplier();
        setVelocity(speed);
    }
}
