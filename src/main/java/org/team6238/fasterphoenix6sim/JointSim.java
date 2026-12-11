package org.team6238.fasterphoenix6sim;

import java.util.function.DoubleUnaryOperator;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

/**
 * Motors turning one joint, with optional gravity and hard stops. Same physics as WPILib's
 * ElevatorSim and SingleJointedArmSim, but light enough to step thousands of times a second.
 */
public class JointSim implements MotorSimPlant {
  private static final double GRAVITY = 9.8;

  /** Speed per volt with nothing holding it back. */
  private final double speedPerVolt;

  /** How quickly it gets to that speed, in 1/seconds. */
  private final double response;

  private final DoubleUnaryOperator gravity;
  private final double min;
  private final double max;

  private double position;
  private double velocity = 0;

  /**
   * @param gearbox every motor on the joint
   * @param rotorPerUnit motor rotations for each mechanism unit
   * @param mass kg, or kg m^2 times the square of radians per unit
   * @param gravity how hard gravity pulls it down at a position, in units/s^2
   */
  private JointSim(
      DCMotor gearbox,
      double rotorPerUnit,
      double mass,
      DoubleUnaryOperator gravity,
      double min,
      double max,
      double start) {
    double rotorRadians = Units.rotationsToRadians(rotorPerUnit);
    speedPerVolt = gearbox.Kv / rotorRadians;
    response = gearbox.Kt * rotorRadians / gearbox.R / mass / speedPerVolt;
    this.gravity = gravity;
    this.min = min;
    this.max = max;
    position = start;
  }

  /** Positions are in meters, starting at the bottom. */
  public static JointSim elevator(
      DCMotor gearbox, double rotorPerMeter, double massKg, double maxHeight) {
    return new JointSim(gearbox, rotorPerMeter, massKg, height -> GRAVITY, 0, maxHeight, 0);
  }

  /**
   * An even rod that pivots at one end. Positions are in rotations.
   *
   * @param horizontal where the arm is level, with positive going up from there
   */
  public static JointSim arm(
      DCMotor gearbox,
      double gearRatio,
      double massKg,
      double lengthMeters,
      double horizontal,
      double min,
      double max,
      double start) {
    double moi = massKg * lengthMeters * lengthMeters / 3;
    double level = Units.radiansToRotations(1.5 * GRAVITY / lengthMeters);
    return new JointSim(
        gearbox,
        gearRatio,
        rotational(moi),
        position -> level * Math.cos(Units.rotationsToRadians(position - horizontal)),
        min,
        max,
        start);
  }

  /** Spins freely. Positions are in rotations. */
  public static JointSim roller(DCMotor gearbox, double gearRatio, double moi) {
    return new JointSim(
        gearbox,
        gearRatio,
        rotational(moi),
        position -> 0,
        Double.NEGATIVE_INFINITY,
        Double.POSITIVE_INFINITY,
        0);
  }

  private static double rotational(double moi) {
    double radiansPerRotation = Units.rotationsToRadians(1);
    return moi * radiansPerRotation * radiansPerRotation;
  }

  @Override
  public void update(double motorVolts, double dtSeconds) {
    // Exact for constant volts and gravity
    double finalSpeed = motorVolts * speedPerVolt - gravity.applyAsDouble(position) / response;
    double decay = Math.exp(-response * dtSeconds);
    double difference = velocity - finalSpeed;
    position += finalSpeed * dtSeconds + difference * (1 - decay) / response;
    velocity = finalSpeed + difference * decay;
    if (position <= min || position >= max) {
      setState(Math.clamp(position, min, max), 0);
    }
  }

  public void setState(double position, double velocity) {
    this.position = position;
    this.velocity = velocity;
  }

  @Override
  public double getMechanismPosition() {
    return position;
  }

  @Override
  public double getMechanismVelocity() {
    return velocity;
  }
}
