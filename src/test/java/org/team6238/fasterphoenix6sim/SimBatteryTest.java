package org.team6238.fasterphoenix6sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.RobotController;

class SimBatteryTest {
  @BeforeEach
  void setUp() {
    HAL.initialize();
    SimHooks.pauseTiming();
    SimBattery.start();
  }

  @AfterEach
  void tearDown() {
    SimBattery.reset();
    RoboRioSim.resetData();
    SimHooks.resumeTiming();
  }

  /** Runs the battery for some time, one robot loop at a time. */
  private static void run(double seconds) {
    for (int i = 0; i < Math.round(seconds / 0.02); i++) {
      SimHooks.stepTiming(0.02);
      SimBattery.update();
    }
  }

  @Test
  void restsAtTwelveVolts() {
    run(0.1);
    assertEquals(12.0, SimBattery.volts(), 1e-9);
    assertEquals(12.0, RobotController.getBatteryVoltage(), 1e-3);
  }

  @Test
  void sagsByResistanceTimesTotalCurrent() {
    SimBattery.addLoad(() -> 100);
    SimBattery.addLoad(() -> 50);
    run(0.5);
    // 12 V - 150 A * 0.020 ohm, like YAMS's example
    assertEquals(9.0, SimBattery.volts(), 0.01);
    assertEquals(9.0, RobotController.getBatteryVoltage(), 0.01);
  }

  @Test
  void recoversWhenTheLoadStops() {
    double[] amps = {200};
    SimBattery.addLoad(() -> amps[0]);
    run(0.5);
    assertTrue(SimBattery.volts() < 8.5);
    amps[0] = 0;
    run(0.5);
    assertEquals(12.0, SimBattery.volts(), 0.01);
  }

  @Test
  void runsDownWhenDischargeIsOn() {
    SimBattery.enableDischarge(18, 12.9, 0.020);
    run(0.1);
    double fresh = SimBattery.volts();
    assertEquals(12.9, fresh, 0.01);

    // 54 A for a minute is 0.9 Ah, but a battery run that hard only gives 60% of its capacity
    SimBattery.addLoad(() -> 54);
    run(60);
    assertEquals(1 - 0.9 / (18 * 0.599), SimBattery.stateOfCharge(), 0.005);
    assertTrue(SimBattery.volts() < fresh - 54 * 0.020);
  }

  @Test
  void passesOnRoboRioVoltageUntilStarted() {
    SimBattery.reset();
    RoboRioSim.setVInVoltage(10.5);
    assertEquals(10.5, SimBattery.volts(), 1e-3);
  }
}
