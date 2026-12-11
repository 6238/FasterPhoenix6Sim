package org.team6238.fasterphoenix6sim;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import java.util.Objects;
import org.wpilib.math.util.Units;
import org.wpilib.system.Notifier;
import org.wpilib.system.Timer;

/**
 * Connects a real TalonFX, running in Phoenix's own simulation, to a {@link MotorSimPlant}. Phoenix
 * runs in real time, so this is slower than {@link FastTalonFXSim} but closer to a real motor.
 *
 * <p>The plant steps every 2 ms on its own thread. At 20 ms, Phoenix sees a stale velocity and its
 * current limit makes highly geared arms shake. A coasting motor is given its own back-EMF instead
 * of the 0 V Phoenix reports, which would brake it. Battery voltage comes from {@link SimBattery}.
 *
 * <pre>{@code
 * TalonFX motor = new TalonFX(10);
 * motor.getConfigurator().apply(config);
 * var sim = new PhoenixTalonFXSim(motor, config, MotorType.KrakenX60, plant);
 * motor.setControl(new VoltageOut(6)); // use the TalonFX as normal
 * }</pre>
 */
public class PhoenixTalonFXSim implements AutoCloseable {
  private static final double STEP_SECS = 0.002;
  private static final double MAX_DT = 0.1;

  /** TalonFX encoder counts per rotor revolution. */
  private static final int ROTOR_CPR = 2048;

  private final TalonFXSimState leaderSim;
  private TalonFXSimState followerSim;
  private CANcoderSimState cancoderSim;
  private double sensorToMechanism;
  private final MotorSimPlant plant;
  private final double rotorPerUnit;
  private final boolean coasts;
  private final double backEmfPerUnitPerSec;
  private final Notifier notifier;
  private final boolean clockwise;
  private final MotorType motorType;
  private volatile double phoenixVolts = 0;
  private double lastTimestamp = Double.NaN;

  /** The rotor turns {@code SensorToMechanismRatio} times per mechanism unit. */
  public PhoenixTalonFXSim(
      TalonFX motor, TalonFXConfiguration config, MotorType motorType, MotorSimPlant plant) {
    this(motor, config, motorType, rotorPerUnit(config), plant);
  }

  /**
   * @param config the one applied to the motor
   * @param rotorPerUnit motor rotations for each mechanism unit
   */
  public PhoenixTalonFXSim(
      TalonFX motor,
      TalonFXConfiguration config,
      MotorType motorType,
      double rotorPerUnit,
      MotorSimPlant plant) {
    this.plant = Objects.requireNonNull(plant, "plant");
    this.rotorPerUnit = rotorPerUnit;
    leaderSim = motor.getSimState();
    leaderSim.Orientation = orientation(clockwise(config));
    leaderSim.setMotorType(motorType);
    leaderSim.setSupplyVoltage(SimBattery.volts());
    coasts = config.MotorOutput.NeutralMode == NeutralModeValue.Coast;
    backEmfPerUnitPerSec =
        Units.rotationsToRadians(rotorPerUnit) / TalonFXModel.voltageMotor(motorType, 1).Kv;
    clockwise = clockwise(config);
    this.motorType = motorType;

    SimBattery.addLoad(this::supplyAmps);
    writeSensors();
    notifier = new Notifier(this::step);
    notifier.setName("PhoenixTalonFXSim " + motor.getDeviceID());
    notifier.startPeriodic(STEP_SECS);
  }

  private static double rotorPerUnit(TalonFXConfiguration config) {
    double ratio = config.Feedback.SensorToMechanismRatio;
    return ratio > 0 ? ratio : 1;
  }

  private static boolean clockwise(TalonFXConfiguration config) {
    return config.MotorOutput.Inverted == InvertedValue.Clockwise_Positive;
  }

  private static ChassisReference orientation(boolean clockwise) {
    return clockwise
        ? ChassisReference.Clockwise_Positive
        : ChassisReference.CounterClockwise_Positive;
  }

  /** Also moves a follower's sensor, for one set to follow the leader. */
  public synchronized PhoenixTalonFXSim withFollower(
      TalonFX follower, MotorAlignmentValue alignment) {
    followerSim = follower.getSimState();
    boolean followerClockwise = alignment == MotorAlignmentValue.Opposed ? !clockwise : clockwise;
    followerSim.Orientation = orientation(followerClockwise);
    followerSim.setMotorType(motorType);
    followerSim.setSupplyVoltage(SimBattery.volts());
    writeSensors();
    return this;
  }

  /**
   * Also moves a CANcoder.
   *
   * @param sensorToMechanism CANcoder rotations per mechanism unit
   */
  public synchronized PhoenixTalonFXSim withCANcoder(CANcoder cancoder, double sensorToMechanism) {
    cancoderSim = cancoder.getSimState();
    cancoderSim.setSupplyVoltage(SimBattery.volts());
    this.sensorToMechanism = sensorToMechanism;
    writeSensors();
    return this;
  }

  private synchronized void step() {
    // Timer.getTimestamp() only changes once per robot loop under AdvantageKit
    double now = Timer.getMonotonicTimestamp();
    double dt = Double.isNaN(lastTimestamp) ? STEP_SECS : now - lastTimestamp;
    lastTimestamp = now;

    double supply = SimBattery.volts();
    leaderSim.setSupplyVoltage(supply);
    if (followerSim != null) {
      followerSim.setSupplyVoltage(supply);
    }
    if (cancoderSim != null) {
      cancoderSim.setSupplyVoltage(supply);
    }
    plant.update(plantVolts(), Math.clamp(dt, 1e-6, MAX_DT));
    writeSensors();
  }

  /**
   * Phoenix shows 0 V when coasting, but the plant would take 0 V to mean the motor's wires are
   * shorted, which brakes it. Coasting disconnects them, so they carry the motor's own voltage and
   * no current.
   */
  private double plantVolts() {
    double volts = leaderSim.getMotorVoltage();
    phoenixVolts = volts;
    if (coasts && volts == 0) {
      return plant.getMechanismVelocity() * backEmfPerUnitPerSec;
    }
    return volts;
  }

  private void writeSensors() {
    double position = plant.getMechanismPosition();
    double velocity = plant.getMechanismVelocity();
    double rotorPosition = Math.round(position * rotorPerUnit * ROTOR_CPR) / (double) ROTOR_CPR;
    double rotorVelocity = velocity * rotorPerUnit;
    leaderSim.setRawRotorPosition(rotorPosition);
    leaderSim.setRotorVelocity(rotorVelocity);
    if (followerSim != null) {
      followerSim.setRawRotorPosition(rotorPosition);
      followerSim.setRotorVelocity(rotorVelocity);
    }
    if (cancoderSim != null) {
      cancoderSim.setRawPosition(position * sensorToMechanism);
      cancoderSim.setVelocity(velocity * sensorToMechanism);
    }
  }

  /** Total supply current of the leader and its follower. */
  private double supplyAmps() {
    return leaderSim.getSupplyCurrent() * (followerSim == null ? 1 : 2);
  }

  /** What Phoenix said it applied at the last plant step. */
  public double getMotorVoltage() {
    return phoenixVolts;
  }

  public TalonFXSimState simState() {
    return leaderSim;
  }

  public MotorSimPlant plant() {
    return plant;
  }

  /** Stops stepping the plant. */
  @Override
  public void close() {
    notifier.close();
  }
}
