package org.team6238.fasterphoenix6sim;

import java.util.List;
import java.util.Map;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.function.DoubleSupplier;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

/**
 * The robot's battery in simulation, shared by every simulated motor, after YAMS's BatterySim. Each
 * motor adds its supply current, and the voltage drops by the battery's resistance times the total,
 * so a hard-working drive slows the elevator down like it would on the real robot.
 *
 * <p>Until {@link #start()}, this just passes on whatever {@link RoboRioSim} says, so tests can
 * pick a battery voltage.
 */
public final class SimBattery {
  /** A charged battery resting under no load. */
  public static final double RESTING_VOLTS = 12.0;

  /** An FRC battery and its wiring. */
  public static final double OHMS = 0.020;

  /**
   * How long the measured current takes to move the voltage. Without it, motors that draw more as
   * the voltage rises can make the voltage swing up and down from one loop to the next.
   */
  private static final double CURRENT_FILTER_SECS = 0.03;

  /** Resting voltage by state of charge, from YAMS's default discharge curve. */
  private static final double EMPTY_VOLTS = 9.0;

  private static final double LOW_CHARGE = 0.2;
  private static final double LOW_CHARGE_VOLTS = 12.0;

  /** Internal resistance triples as the battery empties, from 20 to 60 mΩ in YAMS. */
  private static final double EMPTY_OHMS_FACTOR = 3.0;

  /**
   * How much of its capacity a battery gives at a steady current, averaged by YAMS from five FRC
   * battery makers' data. A battery run hard holds less.
   */
  private static final InterpolatingDoubleTreeMap CAPACITY_BY_AMPS =
      InterpolatingDoubleTreeMap.ofEntries(
          Map.entry(0.9, 1.000),
          Map.entry(18.0, 0.758),
          Map.entry(27.0, 0.718),
          Map.entry(36.0, 0.679),
          Map.entry(45.0, 0.639),
          Map.entry(54.0, 0.599));

  private static final List<DoubleSupplier> loads = new CopyOnWriteArrayList<>();

  private static boolean running = false;
  private static double filteredAmps = 0;
  private static double volts = RESTING_VOLTS;
  private static double lastTimestamp = Double.NaN;

  private static boolean draining = false;
  private static double capacityAmpHours;
  private static double fullVolts;
  private static double fullOhms;
  private static double charge = 1;

  private SimBattery() {}

  /** Forgets every load and starts simulating the battery. */
  public static void start() {
    reset();
    running = true;
  }

  /** Forgets every load and goes back to passing on {@link RoboRioSim}'s voltage. */
  public static void reset() {
    loads.clear();
    running = false;
    draining = false;
    charge = 1;
    filteredAmps = 0;
    volts = RESTING_VOLTS;
    lastTimestamp = Double.NaN;
  }

  /**
   * Adds something that draws from the battery.
   *
   * @param amps its supply current right now
   */
  public static void addLoad(DoubleSupplier amps) {
    loads.add(amps);
  }

  /**
   * Also runs the battery down as it is used. Off by default, so each match starts the same.
   *
   * @param capacityAmpHours an FRC battery holds about 18
   * @param fullVolts resting voltage when charged, about 12.9
   * @param fullOhms internal resistance when charged, about 0.020
   */
  public static void enableDischarge(double capacityAmpHours, double fullVolts, double fullOhms) {
    SimBattery.capacityAmpHours = capacityAmpHours;
    SimBattery.fullVolts = fullVolts;
    SimBattery.fullOhms = fullOhms;
    draining = true;
    charge = 1;
  }

  /** What every simulated motor sees. */
  public static double volts() {
    if (!running) {
      double measured = RobotController.getBatteryVoltage();
      return measured < 8.0 ? 12.0 : measured;
    }
    return volts;
  }

  /** Total supply current of every load. */
  public static double amps() {
    double total = 0;
    for (DoubleSupplier load : loads) {
      total += load.getAsDouble();
    }
    return total;
  }

  /** From 1 when full to 0 when empty. Stays 1 without {@link #enableDischarge}. */
  public static double stateOfCharge() {
    return charge;
  }

  /** Call once a robot loop, after the motors have stepped. */
  public static void update() {
    if (!running) {
      return;
    }
    double now = Timer.getTimestamp();
    double dt = Double.isNaN(lastTimestamp) ? 0 : Math.max(0, now - lastTimestamp);
    lastTimestamp = now;

    double amps = amps();
    filteredAmps += (amps - filteredAmps) * dt / (CURRENT_FILTER_SECS + dt);
    if (draining && amps > 0) {
      double capacity = capacityAmpHours * CAPACITY_BY_AMPS.get(amps);
      charge = Math.max(0, charge - amps * dt / 3600 / capacity);
    }
    volts = Math.max(0, restingVolts() - filteredAmps * ohms());
    RoboRioSim.setVInVoltage(volts);
  }

  private static double restingVolts() {
    if (!draining) {
      return RESTING_VOLTS;
    }
    if (charge < LOW_CHARGE) {
      return EMPTY_VOLTS + (LOW_CHARGE_VOLTS - EMPTY_VOLTS) * charge / LOW_CHARGE;
    }
    return LOW_CHARGE_VOLTS
        + (fullVolts - LOW_CHARGE_VOLTS) * (charge - LOW_CHARGE) / (1 - LOW_CHARGE);
  }

  private static double ohms() {
    return draining ? fullOhms * (1 + (EMPTY_OHMS_FACTOR - 1) * (1 - charge)) : OHMS;
  }
}
