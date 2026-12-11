package org.team6238.fasterphoenix6sim;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

/**
 * Our own copy of how a TalonFX decides its output, for simulating without Phoenix. Phoenix's
 * simulation is closer to a real motor, but it keeps its own clock, so it only works in real time.
 *
 * <p>Copies voltage control with Slot 0 gains, Motion Magic, current limits, soft limits,
 * continuous wrap, and neutral mode. Leaves out kI, the lower supply limit, and CAN delay.
 *
 * <p>Voltage control uses the motor's normal constants unless the request turns FOC on. Torque
 * current control always uses FOC. Battery voltage comes from {@link SimBattery}.
 *
 * <p>Commands go in through {@link #setControl}, with the same request objects as a real TalonFX.
 * MotorCalibrationTest checks this against recordings of Phoenix's simulation.
 *
 * <p>Positions are in mechanism units, the same ones the gains use.
 */
public class TalonFXModel {
  private enum Control {
    NEUTRAL,
    DUTY_CYCLE,
    VOLTAGE,
    TORQUE_CURRENT,
    POSITION,
    MOTION_MAGIC_POSITION,
    VELOCITY,
    MOTION_MAGIC_VELOCITY
  }

  // Without FOC, Phoenix's stator limit is slow. These are fitted to its simulation.

  /** The resistance the stator limit first assumes, with a 12 V battery. */
  private static final double STATOR_LIMIT_OHMS = 0.025;

  /** How fast it then closes in on the real limit, in volts per amp-second. */
  private static final double STATOR_LIMIT_GAIN = 0.35;

  /** While speeding up, it only closes in below about this much back-EMF. */
  private static final double STATOR_LIMIT_STALL_VOLTS = 0.1;

  /** How long it takes to forget that after it stops limiting. */
  private static final double STATOR_LIMIT_FORGET_SECS = 0.1;

  /** How far behind the stator current it measures is, without FOC. */
  private static final double MEASURED_CURRENT_SECS = 0.013;

  private final TalonFXConfiguration talon;
  private final Slot0Configs gains;
  private final double rotorPerUnit;
  private final DCMotor voltageMotor;
  private final DCMotor focMotor;

  // The motor's constants for the current control mode
  private double ohms;
  private double backEmfPerUnitPerSec;

  private Control control = Control.NEUTRAL;
  private double goal = 0;
  private double feedforwardVelocity = 0;
  private double feedforwardAccel = 0;
  private double feedforwardVolts = 0;
  private boolean foc = false;
  private boolean ignoreSoftLimits = false;
  private boolean limitForward = false;
  private boolean limitReverse = false;
  private double maxDutyCycle = 1;
  private double deadband = 0;

  /** Null follows the config's neutral mode. */
  private NeutralModeValue neutralMode = null;

  // Motion Magic's moving target
  private boolean profiling = false;
  private double profilePosition;
  private double profileVelocity;
  private double profileAccel;

  private double position;
  private double velocity;
  private double battery = 12;
  private double volts = 0;
  private boolean coasting = false;
  private double statorAmps = 0;
  private double statorCorrection = 0;

  /**
   * @param rotorPerUnit motor rotations for each mechanism unit
   */
  public TalonFXModel(TalonFXConfiguration talon, MotorType motorType, double rotorPerUnit) {
    this.talon = talon;
    this.rotorPerUnit = rotorPerUnit;
    gains = talon.Slot0;
    voltageMotor = voltageMotor(motorType, 1);
    focMotor =
        switch (motorType) {
          case KrakenX60 -> DCMotor.getKrakenX60Foc(1);
          case KrakenX44 -> DCMotor.getKrakenX44Foc(1);
          default -> throw new IllegalArgumentException("Unsupported motor type " + motorType);
        };
    useMotor(voltageMotor);
  }

  /**
   * The motor as voltage control drives it. Only torque current control uses FOC, which needs a
   * Phoenix Pro licence, so voltage control always commutates the old way.
   */
  public static DCMotor voltageMotor(MotorType motorType, int count) {
    return switch (motorType) {
      case KrakenX60 -> DCMotor.getKrakenX60(count);
      case KrakenX44 -> DCMotor.getKrakenX44(count);
      default -> throw new IllegalArgumentException("Unsupported motor type " + motorType);
    };
  }

  private void useMotor(DCMotor motor) {
    ohms = motor.R;
    backEmfPerUnitPerSec = Units.rotationsToRadians(rotorPerUnit) / motor.Kv;
  }

  /**
   * Runs the control loop once and returns the voltage across the motor's wires. While coasting
   * that is the motor's own voltage, though {@link #volts()} shows 0 like a real TalonFX.
   *
   * @param position what its sensor reads
   */
  public double step(double position, double velocity, double dtSeconds) {
    this.position = position;
    this.velocity = velocity;
    battery = SimBattery.volts();
    useMotor(isFoc() ? focMotor : voltageMotor);
    double backEmf = velocity * backEmfPerUnitPerSec;
    boolean enabled = RobotState.isEnabled();
    if (!enabled) {
      profiling = false;
      statorCorrection = 0;
    }
    double wanted = enabled ? wantedVolts(backEmf, dtSeconds) : Double.NaN;
    coasting = false;
    if (Double.isNaN(wanted) || isPastSoftLimit(wanted) || isLimited(wanted)) {
      NeutralModeValue mode = neutralMode != null ? neutralMode : talon.MotorOutput.NeutralMode;
      coasting = mode == NeutralModeValue.Coast;
      volts = coasting ? backEmf : 0;
    } else {
      double most = battery * maxDutyCycle;
      volts = Math.clamp(limitCurrent(wanted, backEmf, dtSeconds), -most, most);
    }
    double amps = (volts - backEmf) / ohms;
    statorAmps =
        isFoc() ? amps : amps + (statorAmps - amps) * Math.exp(-dtSeconds / MEASURED_CURRENT_SECS);
    return volts;
  }

  /** What the TalonFX reports applying. */
  public double volts() {
    return coasting ? 0 : volts;
  }

  public double statorAmps() {
    return statorAmps;
  }

  public double supplyAmps() {
    return statorAmps * volts / battery;
  }

  /** NaN is neutral. */
  private double wantedVolts(double backEmf, double dt) {
    return switch (control) {
      case NEUTRAL -> Double.NaN;
      case DUTY_CYCLE -> goal * battery;
      case VOLTAGE -> goal;
      case TORQUE_CURRENT -> Math.abs(goal) <= deadband ? Double.NaN : backEmf + goal * ohms;
      case POSITION -> positionLoop(goal, feedforwardVelocity, 0);
      case VELOCITY -> velocityLoop(goal, feedforwardAccel);
      case MOTION_MAGIC_POSITION -> {
        stepPositionProfile(dt);
        yield positionLoop(profilePosition, profileVelocity, profileAccel);
      }
      case MOTION_MAGIC_VELOCITY -> {
        stepVelocityProfile(dt);
        yield velocityLoop(profileVelocity, profileAccel);
      }
    };
  }

  private double positionLoop(double target, double targetVelocity, double accel) {
    double error = target - position;
    if (talon.ClosedLoopGeneral.ContinuousWrap) {
      error = Math.IEEEremainder(error, 1);
    }
    return gains.kP * error
        + gains.kD * (targetVelocity - velocity)
        + feedforward(targetVelocity, accel, error);
  }

  private double velocityLoop(double target, double accel) {
    double error = target - velocity;
    return gains.kP * error + feedforward(target, accel, error);
  }

  private double feedforward(double targetVelocity, double accel, double error) {
    boolean useErrorSign =
        gains.StaticFeedforwardSign == StaticFeedforwardSignValue.UseClosedLoopSign;
    double gravity =
        gains.GravityType == GravityTypeValue.Arm_Cosine
            ? Math.cos(Units.rotationsToRadians(position + gains.GravityArmPositionOffset))
            : 1;
    return gains.kS * Math.signum(useErrorSign ? error : targetVelocity)
        + gains.kV * targetVelocity
        + gains.kA * accel
        + gains.kG * gravity
        + feedforwardVolts;
  }

  private void startProfile() {
    if (!profiling) {
      profiling = true;
      profilePosition = position;
      profileVelocity = velocity;
      profileAccel = 0;
    }
  }

  private void stepPositionProfile(double dt) {
    startProfile();
    if (talon.MotionMagic.MotionMagicJerk > 0) {
      stepSmoothPositionProfile(dt);
      return;
    }
    double maxAccel = talon.MotionMagic.MotionMagicAcceleration;
    double error = goal - profilePosition;
    // Fastest it can go and still stop at the goal
    double speed =
        Math.min(
            talon.MotionMagic.MotionMagicCruiseVelocity, Math.sqrt(2 * maxAccel * Math.abs(error)));
    // Don't step past the goal
    speed = Math.min(speed, Math.abs(error) / dt);
    double change = Math.copySign(speed, error) - profileVelocity;
    change = Math.clamp(change, -maxAccel * dt, maxAccel * dt);
    profileVelocity += change;
    profileAccel = change / dt;
    profilePosition += profileVelocity * dt;
  }

  /** With a jerk limit. Picks the most acceleration that can still stop at the goal. */
  private void stepSmoothPositionProfile(double dt) {
    double jerk = talon.MotionMagic.MotionMagicJerk;
    double maxAccel = talon.MotionMagic.MotionMagicAcceleration;
    double cruise = talon.MotionMagic.MotionMagicCruiseVelocity;
    double low = Math.max(profileAccel - jerk * dt, -maxAccel);
    double high = Math.min(profileAccel + jerk * dt, maxAccel);
    for (int i = 0; i < 20; i++) {
      double accel = (low + high) / 2;
      double newVelocity = profileVelocity + accel * dt;
      // Where its speed ends up if it starts easing off now
      double easedVelocity = newVelocity + accel * Math.abs(accel) / (2 * jerk);
      boolean tooMuch =
          easedVelocity > cruise
              || (easedVelocity > -cruise
                  && profilePosition
                          + newVelocity * dt
                          + stoppingDistance(newVelocity, accel, maxAccel, jerk)
                      > goal);
      if (tooMuch) {
        high = accel;
      } else {
        low = accel;
      }
    }
    profileAccel = (low + high) / 2;
    profileVelocity += profileAccel * dt;
    profilePosition += profileVelocity * dt;
  }

  /** How far it goes before it can stop, with a jerk limit. Negative is backward. */
  private static double stoppingDistance(
      double velocity, double accel, double maxAccel, double jerk) {
    double easeSecs = Math.abs(accel) / jerk;
    double easedVelocity = velocity + accel * easeSecs / 2;
    if (easedVelocity < 0) {
      return -stoppingDistance(-velocity, -accel, maxAccel, jerk);
    }
    if (accel >= 0) {
      // Ease off the acceleration, then stop
      double easing = velocity * easeSecs + accel * easeSecs * easeSecs / 3;
      return easing + stoppingDistance(easedVelocity, maxAccel, jerk);
    }
    // Already slowing down. Same as having started from a higher speed a moment ago.
    double startVelocity = velocity - accel * easeSecs / 2;
    double covered = startVelocity * easeSecs + accel * easeSecs * easeSecs / 6;
    return stoppingDistance(startVelocity, maxAccel, jerk) - covered;
  }

  /** From a steady speed. */
  private static double stoppingDistance(double velocity, double maxAccel, double jerk) {
    double peakAccel = Math.min(maxAccel, Math.sqrt(velocity * jerk));
    return peakAccel == 0 ? 0 : velocity / 2 * (velocity / peakAccel + peakAccel / jerk);
  }

  private void stepVelocityProfile(double dt) {
    startProfile();
    double error = goal - profileVelocity;
    double jerk = talon.MotionMagic.MotionMagicJerk;
    double accel = talon.MotionMagic.MotionMagicAcceleration;
    accel = Math.min(accel, Math.abs(error) / dt);
    if (jerk > 0) {
      // Ease off in time to reach the goal with no acceleration left
      accel = Math.min(accel, Math.sqrt(2 * jerk * Math.abs(error)));
    }
    accel = Math.copySign(accel, error);
    if (jerk > 0) {
      accel = Math.clamp(accel, profileAccel - jerk * dt, profileAccel + jerk * dt);
    }
    profileAccel = accel;
    profileVelocity += accel * dt;
  }

  private boolean isLimited(double wanted) {
    return (limitForward && wanted > 0) || (limitReverse && wanted < 0);
  }

  private boolean isPastSoftLimit(double wanted) {
    if (ignoreSoftLimits) {
      return false;
    }
    var limits = talon.SoftwareLimitSwitch;
    return (limits.ForwardSoftLimitEnable
            && wanted > 0
            && position >= limits.ForwardSoftLimitThreshold)
        || (limits.ReverseSoftLimitEnable
            && wanted < 0
            && position <= limits.ReverseSoftLimitThreshold);
  }

  private boolean isFoc() {
    return foc || control == Control.TORQUE_CURRENT;
  }

  private double limitCurrent(double wanted, double backEmf, double dt) {
    var limits = talon.CurrentLimits;
    double result = Math.clamp(wanted, -battery, battery);
    if (limits.SupplyCurrentLimitEnable) {
      // Supply amps are volts * (volts - backEmf) / ohms / battery. Solve for volts at the limit.
      double root = Math.sqrt(backEmf * backEmf + 4 * limits.SupplyCurrentLimit * battery * ohms);
      result = Math.clamp(result, (backEmf - root) / 2, (backEmf + root) / 2);
    }
    if (limits.StatorCurrentLimitEnable) {
      double limit = limits.StatorCurrentLimit;
      double room = limit * ohms;
      if (!isFoc()) {
        room = Math.min(room, limit * STATOR_LIMIT_OHMS * battery / 12 + statorCorrection);
      }
      double limited = Math.clamp(result, backEmf - room, backEmf + room);
      if (limited != result) {
        // Speeding up holds it back. Braking or pushing doesn't.
        boolean speedingUp = (limited - backEmf) * backEmf > 0;
        double rate = speedingUp ? Math.exp(-Math.abs(backEmf) / STATOR_LIMIT_STALL_VOLTS) : 1;
        statorCorrection += STATOR_LIMIT_GAIN * rate * (limit - Math.abs(statorAmps)) * dt;
        statorCorrection = Math.clamp(statorCorrection, 0, room);
      } else {
        statorCorrection *= Math.exp(-dt / STATOR_LIMIT_FORGET_SECS);
      }
      result = limited;
    }
    return result;
  }

  private void set(Control control, double goal) {
    if (this.control != control) {
      profiling = false;
    }
    this.control = control;
    this.goal = goal;
    feedforwardVelocity = 0;
    feedforwardAccel = 0;
    feedforwardVolts = 0;
    foc = false;
    ignoreSoftLimits = false;
    limitForward = false;
    limitReverse = false;
    maxDutyCycle = 1;
    deadband = 0;
    neutralMode = null;
  }

  private static void requireSlot0(int slot) {
    if (slot != 0) {
      throw new UnsupportedOperationException("TalonFXModel only has Slot 0");
    }
  }

  /**
   * Does what a TalonFX does with this request. Supports {@link DutyCycleOut}, {@link VoltageOut},
   * {@link TorqueCurrentFOC}, {@link PositionVoltage}, {@link VelocityVoltage}, {@link
   * MotionMagicVoltage}, {@link MotionMagicVelocityVoltage}, {@link NeutralOut}, {@link CoastOut}
   * and {@link StaticBrake}, with Slot 0.
   *
   * @throws UnsupportedOperationException for any other request
   */
  public void setControl(ControlRequest request) {
    switch (request) {
      case DutyCycleOut r -> {
        set(Control.DUTY_CYCLE, r.Output);
        common(r.EnableFOC, r.IgnoreSoftwareLimits, r.LimitForwardMotion, r.LimitReverseMotion);
      }
      case VoltageOut r -> {
        set(Control.VOLTAGE, r.Output);
        common(r.EnableFOC, r.IgnoreSoftwareLimits, r.LimitForwardMotion, r.LimitReverseMotion);
      }
      case TorqueCurrentFOC r -> {
        set(Control.TORQUE_CURRENT, r.Output);
        common(true, r.IgnoreSoftwareLimits, r.LimitForwardMotion, r.LimitReverseMotion);
        maxDutyCycle = r.MaxAbsDutyCycle;
        deadband = r.Deadband;
        neutralMode = r.OverrideCoastDurNeutral ? NeutralModeValue.Coast : null;
      }
      case PositionVoltage r -> {
        requireSlot0(r.Slot);
        set(Control.POSITION, r.Position);
        common(r.EnableFOC, r.IgnoreSoftwareLimits, r.LimitForwardMotion, r.LimitReverseMotion);
        feedforwardVelocity = r.Velocity;
        feedforwardVolts = r.FeedForward;
      }
      case VelocityVoltage r -> {
        requireSlot0(r.Slot);
        set(Control.VELOCITY, r.Velocity);
        common(r.EnableFOC, r.IgnoreSoftwareLimits, r.LimitForwardMotion, r.LimitReverseMotion);
        feedforwardAccel = r.Acceleration;
        feedforwardVolts = r.FeedForward;
      }
      case MotionMagicVoltage r -> {
        requireSlot0(r.Slot);
        set(Control.MOTION_MAGIC_POSITION, r.Position);
        common(r.EnableFOC, r.IgnoreSoftwareLimits, r.LimitForwardMotion, r.LimitReverseMotion);
        feedforwardVolts = r.FeedForward;
      }
      case MotionMagicVelocityVoltage r -> {
        requireSlot0(r.Slot);
        set(Control.MOTION_MAGIC_VELOCITY, r.Velocity);
        common(r.EnableFOC, r.IgnoreSoftwareLimits, r.LimitForwardMotion, r.LimitReverseMotion);
        feedforwardVolts = r.FeedForward;
      }
      case NeutralOut r -> set(Control.NEUTRAL, 0);
      case CoastOut r -> {
        set(Control.NEUTRAL, 0);
        neutralMode = NeutralModeValue.Coast;
      }
      case StaticBrake r -> {
        set(Control.NEUTRAL, 0);
        neutralMode = NeutralModeValue.Brake;
      }
      default ->
          throw new UnsupportedOperationException(
              "TalonFXModel doesn't support " + request.getName());
    }
  }

  private void common(
      boolean foc, boolean ignoreSoftLimits, boolean limitForward, boolean limitReverse) {
    this.foc = foc;
    this.ignoreSoftLimits = ignoreSoftLimits;
    this.limitForward = limitForward;
    this.limitReverse = limitReverse;
  }

  /** Call after changing the sensor's position, so Motion Magic doesn't start from the old one. */
  public void restartProfile() {
    profiling = false;
  }
}
