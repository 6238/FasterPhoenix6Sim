package org.team6238.fasterphoenix6sim;

import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.DynamicTest.dynamicTest;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import java.io.IOException;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.stream.Stream;
import org.junit.jupiter.api.DynamicTest;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestFactory;
import org.team6238.fasterphoenix6sim.MotorCalibration.Case;
import org.team6238.fasterphoenix6sim.MotorCalibration.Command;
import org.team6238.fasterphoenix6sim.MotorCalibration.Recording;
import org.team6238.fasterphoenix6sim.MotorCalibration.Result;
import org.wpilib.math.system.DCMotor;

/**
 * Checks that {@link FastTalonFXSim} acts like Phoenix's simulation. {@code ./gradlew recordMotors}
 * records Phoenix again; {@code -Ponly=a,b} records just those cases.
 *
 * <p>The mechanisms and gains are 6238's 2025 robot's, but any would do.
 *
 * <p>Disabling is left out because Phoenix's simulation takes about 90 ms to notice.
 *
 * <p>Plain velocity control of a Kraken X44 is left out too. Phoenix holds it to about 10 A while
 * speeding up, and we don't know why. Motion Magic velocity matches.
 */
class MotorCalibrationTest {
  private static final Path FOLDER = Path.of("src/test/resources/motor-calibration");
  private static final DCMotor X60 = DCMotor.getKrakenX60(1);
  private static final DCMotor X44 = DCMotor.getKrakenX44(1);

  private static final Result LIMITS = new Result(0.1, 1.0, 0.10);

  /**
   * Phoenix's Motion Magic runs a few milliseconds early or late, which changes the volts a lot but
   * the motion very little.
   */
  private static final Result MOTION_MAGIC_LIMITS = new Result(0.75, 5.0, 0.05);

  private static final Set<String> MOTION_MAGIC =
      Set.of(
          "elevatorUpDown",
          "elevatorUpDownFoc",
          "elevatorChangeMind",
          "elevatorSmall",
          "elevatorLowBattery",
          "pivotSwing",
          "pivotChangeMind",
          "intakeArmCycle");

  /**
   * Without FOC, Phoenix's stator limit gives a different amount of headroom from one run to the
   * next, and a move held at the limit the whole way exaggerates it.
   */
  private static final Result FULL_CURRENT_LIMITS = new Result(0.1, 1.5, 0.15);

  private static final Set<String> FULL_CURRENT = Set.of("driveLowBattery", "elevatorStep");

  /**
   * A new point every 20 ms, each one taking Phoenix a different 1 to 15 ms to act on. Two takes of
   * Phoenix disagree with each other by up to 2.5 V here, so ours can't be held closer than that.
   */
  private static final Result TRACKING_LIMITS = new Result(0.2, 1.5, 0.05);

  private static final Set<String> TRACKING = Set.of("elevatorTrack", "pivotTrack", "turnTrack");

  // Recorded settings, as MotorCalibration.parse reads them

  private static final String DRIVE =
      "MotorOutput.NeutralMode=Brake CurrentLimits.StatorCurrentLimit=108.0"
          + " CurrentLimits.SupplyCurrentLimit=55.0 CurrentLimits.SupplyCurrentLowerLimit=55.0"
          + " Feedback.SensorToMechanismRatio=6.2009569377990434 Slot0.kP=0.22 Slot0.kS=0.139"
          + " Slot0.kV=0.76373 Slot0.kA=0.65";
  private static final String TURN =
      "MotorOutput.NeutralMode=Brake Feedback.SensorToMechanismRatio=12.1"
          + " ClosedLoopGeneral.ContinuousWrap=true Slot0.kP=40.0 Slot0.kD=0.2 Slot0.kS=0.139"
          + " Slot0.StaticFeedforwardSign=UseClosedLoopSign";
  private static final String ELEVATOR =
      "MotorOutput.NeutralMode=Brake CurrentLimits.StatorCurrentLimit=90.0"
          + " CurrentLimits.SupplyCurrentLimit=50.0 CurrentLimits.SupplyCurrentLowerTime=0.0"
          + " Feedback.SensorToMechanismRatio=22.22 SoftwareLimitSwitch.ForwardSoftLimitEnable=true"
          + " SoftwareLimitSwitch.ReverseSoftLimitEnable=true"
          + " SoftwareLimitSwitch.ForwardSoftLimitThreshold=2.22"
          + " SoftwareLimitSwitch.ReverseSoftLimitThreshold=0.05"
          + " MotionMagic.MotionMagicCruiseVelocity=3.7 MotionMagic.MotionMagicAcceleration=25.0"
          + " MotionMagic.MotionMagicJerk=350.0 Slot0.kP=170.0 Slot0.kD=5.0 Slot0.kS=0.075"
          + " Slot0.kV=2.63 Slot0.kA=0.05 Slot0.kG=0.285";
  private static final String PIVOT =
      "MotorOutput.NeutralMode=Brake CurrentLimits.StatorCurrentLimit=40.0"
          + " CurrentLimits.SupplyCurrentLimit=30.0 Feedback.SensorToMechanismRatio=85.0"
          + " SoftwareLimitSwitch.ForwardSoftLimitEnable=true"
          + " SoftwareLimitSwitch.ReverseSoftLimitEnable=true"
          + " SoftwareLimitSwitch.ForwardSoftLimitThreshold=0.6666666666666666"
          + " SoftwareLimitSwitch.ReverseSoftLimitThreshold=-0.6666666666666666"
          + " MotionMagic.MotionMagicCruiseVelocity=1.0 MotionMagic.MotionMagicAcceleration=4.0"
          + " Slot0.kP=350.0 Slot0.kD=1.0 Slot0.kV=10.2 Slot0.kG=0.2 Slot0.GravityType=Arm_Cosine"
          + " Slot0.GravityArmPositionOffset=-0.25";
  private static final String INTAKE_ARM =
      "MotorOutput.NeutralMode=Brake CurrentLimits.StatorCurrentLimit=40.0"
          + " CurrentLimits.SupplyCurrentLimit=30.0 Feedback.SensorToMechanismRatio=40.0"
          + " SoftwareLimitSwitch.ForwardSoftLimitEnable=true"
          + " SoftwareLimitSwitch.ReverseSoftLimitEnable=true"
          + " SoftwareLimitSwitch.ForwardSoftLimitThreshold=0.49444444444444446"
          + " SoftwareLimitSwitch.ReverseSoftLimitThreshold=-0.1388888888888889"
          + " MotionMagic.MotionMagicCruiseVelocity=2.1 MotionMagic.MotionMagicAcceleration=18.0"
          + " Slot0.kP=100.0 Slot0.kD=1.0 Slot0.kV=4.8 Slot0.kG=0.15 Slot0.GravityType=Arm_Cosine";
  private static final String ROLLER_COAST =
      "CurrentLimits.StatorCurrentLimit=40.0 CurrentLimits.SupplyCurrentLimit=30.0"
          + " Feedback.SensorToMechanismRatio=3.0";
  private static final String ROLLER = "MotorOutput.NeutralMode=Brake " + ROLLER_COAST;
  private static final String GRIPPER =
      "MotorOutput.NeutralMode=Brake CurrentLimits.StatorCurrentLimit=40.0"
          + " Feedback.SensorToMechanismRatio=9.0 MotionMagic.MotionMagicAcceleration=60.0"
          + " MotionMagic.MotionMagicJerk=600.0 Slot0.kP=0.1 Slot0.kS=0.19 Slot0.kV=0.83";

  private static TalonFXConfiguration talon(String settings) {
    return MotorCalibration.parse(settings);
  }

  private static Command at(double secs, ControlRequest request) {
    return new Command(secs, request);
  }

  // The requests a team without Phoenix Pro sends: FOC off, except for torque current

  private static VoltageOut volts(double volts) {
    return new VoltageOut(volts).withEnableFOC(false);
  }

  private static DutyCycleOut dutyCycle(double output) {
    return new DutyCycleOut(output).withEnableFOC(false);
  }

  private static PositionVoltage position(double position) {
    return new PositionVoltage(position).withEnableFOC(false);
  }

  private static VelocityVoltage velocity(double velocity) {
    return new VelocityVoltage(velocity).withEnableFOC(false);
  }

  private static MotionMagicVoltage motionMagic(double position) {
    return new MotionMagicVoltage(position).withEnableFOC(false);
  }

  private static MotionMagicVelocityVoltage motionMagicVelocity(double velocity) {
    return new MotionMagicVelocityVoltage(velocity).withEnableFOC(false);
  }

  private static final NeutralOut STOP = new NeutralOut();

  /** A wheel carrying a quarter of a robot. */
  private static JointSim wheel() {
    return JointSim.roller(X60, 6.2, 0.04);
  }

  private static JointSim steering() {
    return JointSim.roller(X60, 12.1, 0.02);
  }

  private static JointSim elevator() {
    JointSim sim = JointSim.elevator(DCMotor.getKrakenX60(2), 22.22, 6.8, 2.27);
    sim.setState(0.3, 0);
    return sim;
  }

  private static JointSim pivot(double start) {
    return JointSim.arm(X60, 85, 3.4, 0.61, 0.25, -0.667, 0.667, start);
  }

  private static JointSim intakeArm(double start) {
    return JointSim.arm(X60, 40, 3, 0.24, 0, -0.139, 0.486, start);
  }

  private static JointSim roller() {
    return JointSim.roller(X60, 3, 0.002);
  }

  private static JointSim gripper() {
    return JointSim.roller(X44, 9, 0.002);
  }

  /** Too heavy to move, like a roller with a game piece jammed against its hard stop. */
  private static JointSim stuck(DCMotor motor, double gearRatio) {
    return JointSim.roller(motor, gearRatio, 1000);
  }

  /** Sends a new point every robot loop, like an arm planner or swerve code does. */
  private static List<Command> track(double start, double size, double period, double length) {
    List<Command> commands = new ArrayList<>();
    double rate = 2 * Math.PI / period;
    for (double t = 0; t < length; t += 0.02) {
      double target = start + size * (1 - Math.cos(rate * t)) / 2;
      double speed = size * rate * Math.sin(rate * t) / 2;
      commands.add(at(t, position(target).withVelocity(speed)));
    }
    return commands;
  }

  private static Case x60(
      String name,
      String settings,
      JointSim plant,
      double battery,
      double length,
      Command... commands) {
    return new Case(
        name,
        talon(settings),
        MotorType.KrakenX60,
        null,
        plant,
        battery,
        length,
        List.of(commands));
  }

  private static Case elevatorCase(
      String name, double battery, double length, Command... commands) {
    return new Case(
        name,
        talon(ELEVATOR),
        MotorType.KrakenX60,
        MotorAlignmentValue.Opposed,
        elevator(),
        battery,
        length,
        List.of(commands));
  }

  private static Case x44(
      String name, String settings, JointSim plant, double length, Command... commands) {
    return new Case(
        name, talon(settings), MotorType.KrakenX44, null, plant, 12, length, List.of(commands));
  }

  static List<Case> cases() {
    return List.of(
        // Swerve drive
        x60("driveVoltage", DRIVE, wheel(), 12, 1, at(0, volts(5)), at(0.5, volts(-3))),
        x60(
            "driveDutyCycle",
            DRIVE,
            wheel(),
            11,
            0.8,
            at(0, dutyCycle(0.5)),
            at(0.4, dutyCycle(-0.2))),
        x60(
            "driveVelocity",
            DRIVE,
            wheel(),
            12,
            1.5,
            at(0, velocity(4)),
            at(0.6, velocity(1)),
            at(1, velocity(-2))),
        x60(
            "driveFullReverse",
            DRIVE,
            wheel(),
            12,
            1.8,
            at(0, velocity(14)),
            at(0.9, velocity(-14))),
        x60("driveLowBattery", DRIVE, wheel(), 9, 1.2, at(0, velocity(14)), at(0.8, velocity(0))),
        x60(
            "drivePushing",
            DRIVE,
            stuck(X60, 6.2),
            12,
            0.6,
            at(0, velocity(10)),
            at(0.3, volts(-12))),
        x60("driveBrake", DRIVE, wheel(), 12, 1, at(0, volts(8)), at(0.6, STOP)),

        // Swerve steering
        x60(
            "turnSmall",
            TURN,
            steering(),
            12,
            0.6,
            at(0, position(0.02)),
            at(0.3, position(-0.02))),
        x60("turnLarge", TURN, steering(), 12, 0.8, at(0, position(0.25)), at(0.4, position(0))),
        x60("turnWrap", TURN, steering(), 12, 1.2, at(0, position(0.45)), at(0.6, position(-0.45))),
        new Case(
            "turnTrack",
            talon(TURN),
            MotorType.KrakenX60,
            null,
            steering(),
            12,
            1.2,
            track(0, 0.8, 1.2, 1.2)),

        // Elevator, two motors
        elevatorCase("elevatorUpDown", 12, 2.6, at(0, motionMagic(2)), at(1.3, motionMagic(0.2))),
        elevatorCase(
            "elevatorChangeMind", 12, 1.5, at(0, motionMagic(2)), at(0.3, motionMagic(0.4))),
        elevatorCase("elevatorSmall", 12, 0.6, at(0, motionMagic(0.35))),
        new Case(
            "elevatorTrack",
            talon(ELEVATOR),
            MotorType.KrakenX60,
            MotorAlignmentValue.Opposed,
            elevator(),
            12,
            1.6,
            track(0.3, 1.6, 1.6, 1.6)),
        elevatorCase("elevatorStep", 12, 1, at(0, position(0.8))),
        elevatorCase("elevatorLowBattery", 9, 1.5, at(0, motionMagic(2))),
        elevatorCase("elevatorSoftLimit", 12, 1.6, at(0, volts(8)), at(1.2, volts(-3))),

        // Arm
        x60(
            "pivotSwing",
            PIVOT,
            pivot(0.5),
            12,
            1.8,
            at(0, motionMagic(0.5)),
            at(0.1, motionMagic(-0.5))),
        x60(
            "pivotChangeMind",
            PIVOT,
            pivot(0),
            12,
            1.4,
            at(0, motionMagic(0.5)),
            at(0.4, motionMagic(0.1))),
        new Case(
            "pivotTrack",
            talon(PIVOT),
            MotorType.KrakenX60,
            null,
            pivot(0),
            12,
            1.6,
            track(0, 0.5, 1.6, 1.6)),
        x60("pivotHoldLevel", PIVOT, pivot(0.25), 12, 0.5, at(0, position(0.25))),
        x60("pivotSoftLimit", PIVOT, pivot(0.5), 12, 0.8, at(0, volts(6))),

        // Ground intake
        x60(
            "intakeArmCycle",
            INTAKE_ARM,
            intakeArm(0.486),
            12,
            1.6,
            at(0, motionMagic(-0.128)),
            at(0.8, motionMagic(0.486))),
        x60("rollerSpin", ROLLER, roller(), 12, 0.8, at(0, volts(8)), at(0.4, volts(-6))),
        x60("rollerCoast", ROLLER_COAST, roller(), 12, 0.8, at(0, volts(8)), at(0.3, STOP)),
        x60("rollerStuck", ROLLER, stuck(X60, 3), 12, 0.6, at(0, volts(8)), at(0.3, volts(0.5))),
        x60(
            "rollerCurrent",
            ROLLER,
            roller(),
            12,
            0.5,
            at(0, new TorqueCurrentFOC(15)),
            at(0.25, new TorqueCurrentFOC(-15))),

        // End effector, a Kraken X44
        x44(
            "gripperIntake",
            GRIPPER,
            gripper(),
            1.6,
            at(0, motionMagicVelocity(-7)),
            at(0.6, volts(6)),
            at(1, motionMagicVelocity(-7))),
        x44("gripperStuck", GRIPPER, stuck(X44, 9), 0.6, at(0, volts(-9)), at(0.3, volts(-1.5))),

        // FOC voltage, for teams with Phoenix Pro. These show FOC requests work, but can't tell FOC
        // from non-FOC: the plant decides the torque, and Phoenix's non-FOC current limit leaves
        // about as much headroom as FOC's lower resistance does.
        x60(
            "driveVelocityFoc",
            DRIVE,
            wheel(),
            12,
            1.5,
            at(0, velocity(4).withEnableFOC(true)),
            at(0.6, velocity(1).withEnableFOC(true)),
            at(1, velocity(-2).withEnableFOC(true))),
        elevatorCase(
            "elevatorUpDownFoc",
            12,
            2.6,
            at(0, motionMagic(2).withEnableFOC(true)),
            at(1.3, motionMagic(0.2).withEnableFOC(true))),
        x60(
            "rollerStuckFoc",
            ROLLER,
            stuck(X60, 3),
            12,
            0.6,
            at(0, volts(8).withEnableFOC(true)),
            at(0.3, volts(0.5).withEnableFOC(true))));
  }

  /** Run with {@code ./gradlew recordMotors}. */
  @Test
  @Tag("calibrate")
  void record() throws Exception {
    String only = System.getProperty("only", "");
    for (Case test : cases()) {
      if (!only.isEmpty() && !Set.of(only.split(",")).contains(test.name())) {
        continue;
      }
      List<Recording> takes = MotorCalibration.record(test);
      for (int take = 0; take < takes.size(); take++) {
        takes.get(take).save(file(test, take));
      }
    }
  }

  /** Changing a case here means recording it again. */
  @TestFactory
  Stream<DynamicTest> matchesPhoenix() {
    return cases().stream().map(test -> dynamicTest(test.name(), () -> check(test)));
  }

  private static Path file(Case test, int take) {
    return FOLDER.resolve(test.name() + "-" + take + ".csv");
  }

  /** Most takes have to match. A real mistake in our motor shows up in all of them. */
  private static void check(Case test) throws IOException {
    Result limits =
        MOTION_MAGIC.contains(test.name())
            ? MOTION_MAGIC_LIMITS
            : FULL_CURRENT.contains(test.name())
                ? FULL_CURRENT_LIMITS
                : TRACKING.contains(test.name()) ? TRACKING_LIMITS : LIMITS;
    List<String> summaries = new ArrayList<>();
    int matched = 0;
    for (int take = 0; take < MotorCalibration.TAKES; take++) {
      Result result = MotorCalibration.compare(test, Recording.load(file(test, take)));
      boolean ok =
          result.typicalVolts() <= limits.typicalVolts()
              && result.worstVolts() <= limits.worstVolts()
              && result.motion() <= limits.motion();
      matched += ok ? 1 : 0;
      summaries.add(
          String.format(
              "%s%.2f/%.2f V %.1f%%",
              ok ? "" : "!", result.typicalVolts(), result.worstVolts(), result.motion() * 100));
    }
    String summary =
        String.format(
            "%-18s typical/worst volts off, motion: %s", test.name(), String.join("  ", summaries));
    System.out.println(summary);
    assertTrue(matched * 2 > MotorCalibration.TAKES, summary);
  }
}
