package org.team6238.fasterphoenix6sim;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import java.util.Objects;
import org.wpilib.system.Timer;

/**
 * A TalonFX and what it turns, simulated without Phoenix, so it runs as fast as the computer can.
 * Use it like a TalonFX: send requests with {@link #setControl} and read the sensor back.
 *
 * <pre>{@code
 * var sim = new FastTalonFXSim(config, MotorType.KrakenX60, JointSim.roller(gearbox, 3, 0.002));
 * sim.setControl(new VoltageOut(6));
 * sim.update(); // once a robot loop
 * double rps = sim.getVelocity();
 * }</pre>
 *
 * <p>Positions and velocities are in mechanism units, after {@code SensorToMechanismRatio}.
 */
public class FastTalonFXSim {
  /** A TalonFX runs its control loop at 1 kHz. */
  private static final double STEP_SECS = 0.001;

  private final TalonFXModel talon;
  private final MotorSimPlant plant;

  /** Added to the plant's position, like the offset {@link #setPosition} makes. */
  private double sensorOffset = 0;

  private double lastTimestamp = Double.NaN;

  /** One motor, with the rotor turning {@code SensorToMechanismRatio} times per mechanism unit. */
  public FastTalonFXSim(TalonFXConfiguration config, MotorType motorType, MotorSimPlant plant) {
    this(config, motorType, rotorPerUnit(config), 1, plant);
  }

  /**
   * @param rotorPerUnit motor rotations for each mechanism unit
   * @param motors how many motors share the load, the leader and its followers. Only changes how
   *     much they draw from {@link SimBattery}; the plant should already know about all of them.
   */
  public FastTalonFXSim(
      TalonFXConfiguration config,
      MotorType motorType,
      double rotorPerUnit,
      int motors,
      MotorSimPlant plant) {
    this.plant = Objects.requireNonNull(plant, "plant");
    talon = new TalonFXModel(config, motorType, rotorPerUnit);
    SimBattery.addLoad(() -> talon.supplyAmps() * motors);
  }

  private static double rotorPerUnit(TalonFXConfiguration config) {
    double ratio = config.Feedback.SensorToMechanismRatio;
    return ratio > 0 ? ratio : 1;
  }

  /** Same as a TalonFX's setControl. See {@link TalonFXModel#setControl} for what's supported. */
  public void setControl(ControlRequest request) {
    talon.setControl(request);
  }

  /** Catches up to {@link Timer#getTimestamp()}. Call once a robot loop. */
  public void update() {
    double now = Timer.getTimestamp();
    if (!Double.isNaN(lastTimestamp)) {
      update(now - lastTimestamp);
    }
    lastTimestamp = now;
  }

  /** Runs for this long, in 1 ms steps like the real control loop. */
  public void update(double dtSeconds) {
    long steps = Math.round(dtSeconds / STEP_SECS);
    for (long i = 0; i < steps; i++) {
      plant.update(talon.step(getPosition(), plant.getMechanismVelocity(), STEP_SECS), STEP_SECS);
    }
  }

  /** What the sensor reads. */
  public double getPosition() {
    return plant.getMechanismPosition() + sensorOffset;
  }

  public double getVelocity() {
    return plant.getMechanismVelocity();
  }

  /** Same as a TalonFX's getMotorVoltage: 0 while coasting. */
  public double getMotorVoltage() {
    return talon.volts();
  }

  public double getStatorCurrent() {
    return talon.statorAmps();
  }

  public double getSupplyCurrent() {
    return talon.supplyAmps();
  }

  /** Same as a TalonFX's setPosition: changes what the sensor reads, not where it is. */
  public void setPosition(double position) {
    sensorOffset = position - plant.getMechanismPosition();
    talon.restartProfile();
  }

  /** The model underneath, for anything this doesn't pass on. */
  public TalonFXModel model() {
    return talon;
  }

  public MotorSimPlant plant() {
    return plant;
  }
}
