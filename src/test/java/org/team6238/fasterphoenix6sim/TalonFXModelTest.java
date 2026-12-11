package org.team6238.fasterphoenix6sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.StaticBrake;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.RoboRioSim;

class TalonFXModelTest {
  private TalonFXConfiguration config;

  @BeforeEach
  void setUp() {
    HAL.initialize();
    RoboRioSim.setVInVoltage(12);
    MotorCalibration.setEnabled(true);
    config = new TalonFXConfiguration();
    config.Feedback.SensorToMechanismRatio = 3;
  }

  @AfterEach
  void tearDown() {
    MotorCalibration.setEnabled(false);
    RoboRioSim.resetData();
    SimBattery.reset();
  }

  private FastTalonFXSim roller() {
    return new FastTalonFXSim(
        config, MotorType.KrakenX60, JointSim.roller(DCMotor.getKrakenX60(1), 3, 0.002));
  }

  @Test
  void appliesVoltage() {
    var sim = roller();
    sim.setControl(new VoltageOut(6));
    sim.update(0.5);
    assertEquals(6, sim.getMotorVoltage(), 1e-9);
    assertTrue(sim.getVelocity() > 0);
  }

  @Test
  void dutyCycleScalesWithBattery() {
    RoboRioSim.setVInVoltage(10);
    // Starting from a stop would hit the default current limits
    config.CurrentLimits.StatorCurrentLimitEnable = false;
    config.CurrentLimits.SupplyCurrentLimitEnable = false;
    var sim = roller();
    sim.setControl(new DutyCycleOut(0.5));
    sim.update(0.01);
    assertEquals(5, sim.getMotorVoltage(), 1e-9);
  }

  @Test
  void coastOutCoastsEvenInBrakeMode() {
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    var braking = roller();
    var coasting = roller();
    for (var sim : new FastTalonFXSim[] {braking, coasting}) {
      sim.setControl(new VoltageOut(8));
      sim.update(0.3);
    }
    braking.setControl(new StaticBrake());
    coasting.setControl(new CoastOut());
    braking.update(0.05);
    coasting.update(0.05);
    assertTrue(coasting.getVelocity() > 2 * braking.getVelocity());
    assertEquals(0, coasting.getMotorVoltage());
  }

  @Test
  void setPositionMovesTheSensorNotTheMechanism() {
    var sim = roller();
    sim.setPosition(5);
    assertEquals(5, sim.getPosition(), 1e-9);
    assertEquals(0, sim.plant().getMechanismPosition(), 1e-9);
  }

  @Test
  void refusesWhatItCantDo() {
    var sim = roller();
    assertThrows(
        UnsupportedOperationException.class,
        () -> sim.setControl(new Follower(1, MotorAlignmentValue.Aligned)));
    assertThrows(
        UnsupportedOperationException.class,
        () -> sim.setControl(new PositionVoltage(1).withSlot(1)));
  }
}
