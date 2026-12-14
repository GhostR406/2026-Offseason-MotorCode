package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;

import java.util.function.Supplier;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.util.concurrent.Event;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.io.motor.MotorIO.PIDSlot;
import frc.lib.mechanisms.flywheel.FlywheelMechanism;
import frc.robot.Constants.TurboLikeTheHorse550Constants;

public class RaycasterSubsystem extends SubsystemBase {
    private final FlywheelMechanism<?> _io;
    private final Timer _t;

    public RaycasterSubsystem(FlywheelMechanism<?> io) {
        _io = io;
        _t = new Timer();
    }

    public Command runVelocity(Supplier<AngularVelocity> velocity) {
        return Commands.run(() -> {
            System.out.println("Running Velocity: " + String.valueOf(velocity.get()));
            _io.runVelocity(velocity.get(), PIDSlot.SLOT_1);
        }, this).withName("Running to " + String.valueOf(velocity.get().magnitude()));
    }

    public Command runToPosition(double goalDegrees) {
        return Commands.run(() -> {
            System.out.println("Running to Position: " + String.valueOf(goalDegrees));
            _io.runUnprofiledPosition(Degrees.of(goalDegrees), PIDSlot.SLOT_0);
        }, this).withName("Running to " + String.valueOf(goalDegrees));
    }

    public Command runSinWave(double goalRotations) {
        return Commands.runOnce(() -> {
            System.out.println("Wave Started");
            _t.start();
        }, this)
        .andThen(Commands.run(() -> {
            System.out.println("Wave Running");
            _io.runUnprofiledPosition(Rotations.of(Math.sin(_t.get())*goalRotations), PIDSlot.SLOT_0);
        }, this).withName("Running to " + String.valueOf(goalRotations)))
        .finallyDo(() -> {
            System.out.println("Wave Stopped");
            _t.stop();
        });
    }

    public Command runToStop() {
        return Commands.runOnce(() -> {
            System.out.println("Braking!!!!");
            _io.runBrake();
        }, this).withName("Braking");
    }

    @Override
    public void periodic() {
        super.periodic();
        _io.periodic();
    }
}
