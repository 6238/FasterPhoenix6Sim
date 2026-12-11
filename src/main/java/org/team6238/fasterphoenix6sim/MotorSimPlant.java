package org.team6238.fasterphoenix6sim;

import java.util.Objects;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.SingleJointedArmSim;

/**
 * What a simulated motor turns: a mechanism that moves when given volts. {@link JointSim} is a fast
 * one, and the static methods here wrap WPILib's physics simulations.
 *
 * <p>Positions and velocities are reported in mechanism units matching {@code
 * config.talon.Feedback.SensorToMechanismRatio} (for example, meters &amp; m/s for an elevator, or
 * mechanism rotations &amp; rot/s for an arm, flywheel, or roller).
 */
public interface MotorSimPlant {
  void update(double motorVolts, double dtSeconds);

  double getMechanismPosition();

  double getMechanismVelocity();

  /** Wraps a WPILib {@link ElevatorSim} (mechanism units: meters and m/s). */
  static MotorSimPlant elevator(ElevatorSim sim) {
    Objects.requireNonNull(sim, "sim");
    return new MotorSimPlant() {
      @Override
      public void update(double motorVolts, double dtSeconds) {
        sim.setInputVoltage(motorVolts);
        sim.update(dtSeconds);
      }

      @Override
      public double getMechanismPosition() {
        return sim.getPosition();
      }

      @Override
      public double getMechanismVelocity() {
        return sim.getVelocity();
      }
    };
  }

  /** Wraps a WPILib {@link SingleJointedArmSim} (mechanism units: rotations and rot/s). */
  static MotorSimPlant arm(SingleJointedArmSim sim) {
    return arm(sim, 0.0);
  }

  /**
   * Same as {@link #arm(SingleJointedArmSim)}, for a mechanism whose zero is not horizontal.
   *
   * @param zeroAngleRot where mechanism zero sits in the sim's frame (0 = horizontal, -0.25 =
   *     straight down)
   */
  static MotorSimPlant arm(SingleJointedArmSim sim, double zeroAngleRot) {
    Objects.requireNonNull(sim, "sim");
    return new MotorSimPlant() {
      @Override
      public void update(double motorVolts, double dtSeconds) {
        sim.setInputVoltage(motorVolts);
        sim.update(dtSeconds);
      }

      @Override
      public double getMechanismPosition() {
        return Units.radiansToRotations(sim.getAngle()) - zeroAngleRot;
      }

      @Override
      public double getMechanismVelocity() {
        return Units.radiansToRotations(sim.getVelocity());
      }
    };
  }

  /** Wraps a WPILib {@link FlywheelSim} (mechanism units: rotations and rot/s). */
  static MotorSimPlant flywheel(FlywheelSim sim) {
    Objects.requireNonNull(sim, "sim");
    return new MotorSimPlant() {
      private double positionRot = 0.0;

      @Override
      public void update(double motorVolts, double dtSeconds) {
        sim.setInputVoltage(motorVolts);
        sim.update(dtSeconds);
        positionRot += Units.radiansToRotations(sim.getAngularVelocity()) * dtSeconds;
      }

      @Override
      public double getMechanismPosition() {
        return positionRot;
      }

      @Override
      public double getMechanismVelocity() {
        return Units.radiansToRotations(sim.getAngularVelocity());
      }
    };
  }

  /** Wraps a WPILib {@link DCMotorSim} (mechanism units: rotations and rot/s). */
  static MotorSimPlant dcMotor(DCMotorSim sim) {
    Objects.requireNonNull(sim, "sim");
    return new MotorSimPlant() {
      @Override
      public void update(double motorVolts, double dtSeconds) {
        sim.setInputVoltage(motorVolts);
        sim.update(dtSeconds);
      }

      @Override
      public double getMechanismPosition() {
        return Units.radiansToRotations(sim.getAngularPosition());
      }

      @Override
      public double getMechanismVelocity() {
        return Units.radiansToRotations(sim.getAngularVelocity());
      }
    };
  }
}
