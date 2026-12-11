package org.team6238.fasterphoenix6sim;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.RoboRioSim;

/**
 * Checks {@link FastTalonFXSim} against Phoenix's own simulation. Phoenix is slow, so it runs once
 * and its answers are saved to a file. The checks only need the file.
 */
public final class MotorCalibration {
  /**
   * Phoenix's simulation takes this long to act on a command. It changes from one command to the
   * next, because Phoenix only sends them every 10 ms and runs in real time.
   */
  private static final double[] DELAYS_SECS = {0.002, 0.005, 0.008, 0.011, 0.015, 0.020};

  private static final double TYPICAL_DELAY_SECS = 0.005;

  /** Moves can be this much early or late. */
  private static final int TIMING_SLACK_MS = 20;

  private static final double STEP_SECS = 0.001;

  /** Phoenix recordings with a longer pause than this are redone. */
  private static final double MAX_GAP_SECS = 0.008;

  private static final int MAX_TRIES = 10;

  /**
   * Phoenix is recorded this many times. Its command delay changes from run to run, so it doesn't
   * always agree with itself, and one unlucky take shouldn't fail a case.
   */
  public static final int TAKES = 3;

  private MotorCalibration() {}

  public record Command(double atSecs, ControlRequest request) {}

  /**
   * One thing to try on a motor.
   *
   * @param follower how a second motor follows the first, or null for just one
   * @param plant what the motor turns
   */
  public record Case(
      String name,
      TalonFXConfiguration talon,
      MotorType motorType,
      MotorAlignmentValue follower,
      JointSim plant,
      double batteryVolts,
      double lengthSecs,
      List<Command> commands) {}

  /** Phoenix's simulation allows ids up to 62, and each one can only be used once. */
  private static int nextId = 1;

  private static final CANBus BUS = new CANBus();

  /**
   * @param command how many commands had been sent
   * @param position what the motor's sensor read when it picked these volts
   */
  public record Sample(
      double time,
      int command,
      double position,
      double velocity,
      double volts,
      double statorAmps,
      double supplyAmps) {}

  /** The motor settings are saved too, so retuning the robot doesn't make a recording wrong. */
  public record Recording(TalonFXConfiguration talon, List<Sample> samples) {
    public void save(Path file) throws IOException {
      List<String> lines = new ArrayList<>();
      lines.add(describe(talon));
      lines.add("time,command,position,velocity,volts,statorAmps,supplyAmps");
      for (Sample s : samples) {
        lines.add(
            String.format(
                Locale.ROOT,
                "%.4f,%d,%.5f,%.4f,%.3f,%.2f,%.2f",
                s.time,
                s.command,
                s.position,
                s.velocity,
                s.volts,
                s.statorAmps,
                s.supplyAmps));
      }
      Files.createDirectories(file.getParent());
      Files.writeString(file, String.join("\n", lines) + "\n");
    }

    public static Recording load(Path file) throws IOException {
      List<String> lines = Files.readAllLines(file);
      TalonFXConfiguration talon = parse(lines.get(0));
      List<Sample> samples = new ArrayList<>();
      for (String line : lines.subList(2, lines.size())) {
        String[] c = line.split(",");
        samples.add(
            new Sample(
                Double.parseDouble(c[0]),
                Integer.parseInt(c[1]),
                Double.parseDouble(c[2]),
                Double.parseDouble(c[3]),
                Double.parseDouble(c[4]),
                Double.parseDouble(c[5]),
                Double.parseDouble(c[6])));
      }
      return new Recording(talon, samples);
    }
  }

  /** Every setting that isn't Phoenix's default, like {@code Slot0.kP=40.0 Slot0.kD=0.2}. */
  private static String describe(TalonFXConfiguration talon) {
    TalonFXConfiguration defaults = new TalonFXConfiguration();
    List<String> settings = new ArrayList<>();
    try {
      for (Field group : TalonFXConfiguration.class.getFields()) {
        for (Field setting : group.getType().getFields()) {
          Object value = setting.get(group.get(talon));
          if (!Modifier.isStatic(setting.getModifiers())
              && !value.equals(setting.get(group.get(defaults)))) {
            String text = value instanceof Enum<?> e ? e.name() : value.toString();
            settings.add(group.getName() + "." + setting.getName() + "=" + text);
          }
        }
      }
    } catch (IllegalAccessException e) {
      throw new IllegalStateException(e);
    }
    return String.join(" ", settings);
  }

  /**
   * Undoes {@link #describe}, so {@code "Slot0.kP=40.0 Slot0.kD=0.2"} is a config with those gains.
   * Phoenix's own deserialize() reads every decimal as 0.
   */
  @SuppressWarnings({"unchecked", "rawtypes"})
  public static TalonFXConfiguration parse(String settings) {
    TalonFXConfiguration talon = new TalonFXConfiguration();
    try {
      for (String text : settings.isBlank() ? new String[0] : settings.split(" ")) {
        String[] parts = text.split("[.=]", 3);
        Object group = TalonFXConfiguration.class.getField(parts[0]).get(talon);
        Field setting = group.getClass().getField(parts[1]);
        Class<?> type = setting.getType();
        Object value;
        if (type == double.class) {
          value = Double.valueOf(parts[2]);
        } else if (type == boolean.class) {
          value = Boolean.valueOf(parts[2]);
        } else if (type == int.class) {
          value = Integer.valueOf(parts[2]);
        } else {
          value = Enum.valueOf((Class<? extends Enum>) type, parts[2]);
        }
        setting.set(group, value);
      }
    } catch (ReflectiveOperationException e) {
      throw new IllegalArgumentException("Bad motor settings: " + settings, e);
    }
    return talon;
  }

  public static void setEnabled(boolean enabled) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  /** While recording, passes everything on to a plant and writes it down. */
  private static class Recorder implements MotorSimPlant {
    final JointSim plant;
    final List<Sample> samples = new ArrayList<>();
    volatile TalonFXSimState state;
    volatile PhoenixTalonFXSim motor;
    volatile boolean recording = false;
    volatile int command = 0;
    volatile double time = 0;
    double worstGap = 0;

    Recorder(JointSim plant) {
      this.plant = plant;
    }

    @Override
    public synchronized void update(double volts, double dt) {
      if (!recording) {
        // Hold still, so gravity doesn't move it while the sensor is being zeroed
        return;
      }
      // dt has already passed, so these volts are what Phoenix had picked by the end of it.
      // Phoenix's own reading, since a coasting plant is given the motor's voltage instead of 0.
      // The one the plant got: Phoenix runs on its own thread and may have moved on since.
      time += dt;
      worstGap = Math.max(worstGap, dt);
      samples.add(
          new Sample(
              time,
              command,
              plant.getMechanismPosition(),
              plant.getMechanismVelocity(),
              motor.getMotorVoltage(),
              state.getTorqueCurrent(),
              state.getSupplyCurrent()));
      plant.update(volts, dt);
    }

    @Override
    public synchronized double getMechanismPosition() {
      return plant.getMechanismPosition();
    }

    @Override
    public synchronized double getMechanismVelocity() {
      return plant.getMechanismVelocity();
    }
  }

  /** Runs Phoenix's simulation in real time, {@link #TAKES} times. */
  public static List<Recording> record(Case test) throws InterruptedException {
    HAL.initialize();
    RoboRioSim.setVInVoltage(test.batteryVolts);
    double startPosition = test.plant.getMechanismPosition();
    Recorder recorder = new Recorder(test.plant);
    int id = nextId++;
    TalonFX motor = new TalonFX(id, BUS);
    motor.getConfigurator().apply(test.talon);
    PhoenixTalonFXSim sim = new PhoenixTalonFXSim(motor, test.talon, test.motorType, recorder);
    if (test.follower != null) {
      TalonFX follower = new TalonFX(nextId++, BUS);
      // A follower's soft limits override following it
      TalonFXConfiguration followerConfig = test.talon.clone();
      followerConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
      followerConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
      follower.getConfigurator().apply(followerConfig);
      follower.setControl(new Follower(id, test.follower));
      sim.withFollower(follower, test.follower);
    }
    recorder.state = sim.simState();
    recorder.motor = sim;

    List<Recording> takes = new ArrayList<>();
    for (int attempt = 0; attempt < MAX_TRIES * TAKES && takes.size() < TAKES; attempt++) {
      setEnabled(false);
      motor.setControl(new NeutralOut());
      Thread.sleep(100);
      synchronized (recorder) {
        test.plant.setState(startPosition, 0);
      }
      Thread.sleep(50);
      motor.setPosition(recorder.getMechanismPosition());
      motor.getPosition().waitForUpdate(0.1);
      setEnabled(true);
      Thread.sleep(100);

      synchronized (recorder) {
        recorder.samples.clear();
        recorder.worstGap = 0;
        recorder.time = 0;
        recorder.command = 0;
        test.plant.setState(startPosition, 0);
        recorder.recording = true;
      }
      double nextDriverStation = 0;
      while (recorder.time < test.lengthSecs) {
        int next = recorder.command;
        if (next < test.commands.size() && recorder.time >= test.commands.get(next).atSecs) {
          recorder.command = next + 1;
          motor.setControl(test.commands.get(next).request);
        }
        if (recorder.time >= nextDriverStation) {
          nextDriverStation += 0.02;
          DriverStationSim.notifyNewData();
        }
        Thread.sleep(0, 500_000);
      }
      synchronized (recorder) {
        recorder.recording = false;
      }
      motor.setControl(new NeutralOut());
      if (recorder.worstGap <= MAX_GAP_SECS) {
        takes.add(new Recording(test.talon, List.copyOf(recorder.samples)));
      } else {
        System.out.printf("%s: %.0f ms pause, redoing%n", test.name, recorder.worstGap * 1000);
      }
    }
    sim.close();
    if (takes.size() < TAKES) {
      throw new IllegalStateException("This computer is too busy to record " + test.name);
    }
    return takes;
  }

  /** Moves the way a recording did, whatever the motor does. */
  private static class Playback implements MotorSimPlant {
    final List<Sample> samples;
    double time = 0;
    int next = 1;

    Playback(List<Sample> samples) {
      this.samples = samples;
    }

    private double between(double before, double after) {
      double start = samples.get(next - 1).time;
      double fraction = (time - start) / (samples.get(next).time - start);
      return before + (after - before) * Math.clamp(fraction, 0, 1);
    }

    @Override
    public void update(double volts, double dt) {
      time += dt;
      while (next < samples.size() - 1 && samples.get(next).time < time) {
        next++;
      }
    }

    @Override
    public double getMechanismPosition() {
      return between(samples.get(next - 1).position, samples.get(next).position);
    }

    @Override
    public double getMechanismVelocity() {
      return between(samples.get(next - 1).velocity, samples.get(next).velocity);
    }
  }

  /**
   * How far off our motor was.
   *
   * @param typicalVolts half the time it was closer than this
   * @param worstVolts 95% of the time it was closer than this
   * @param motion biggest position error, as a fraction of the whole move
   */
  public record Result(double typicalVolts, double worstVolts, double motion) {}

  public static Result compare(Case test, Recording recording) {
    // Show our motor the same positions Phoenix saw, and compare what each one did
    List<List<Sample>> replays = new ArrayList<>();
    for (double delay : DELAYS_SECS) {
      replays.add(run(test, recording, new Playback(recording.samples), delay));
    }
    // Then let our motor do the whole thing by itself
    Sample start = recording.samples.getFirst();
    test.plant.setState(start.position, start.velocity);
    List<Sample> simulated = run(test, recording, test.plant, TYPICAL_DELAY_SECS);

    List<Double> voltErrors = new ArrayList<>();
    double positionError = 0;
    for (Sample phoenix : recording.samples) {
      int ms = (int) Math.round(phoenix.time / STEP_SECS);
      if (ms >= simulated.size()) {
        break;
      }
      voltErrors.add(
          distance(phoenix.volts, replays.stream().mapToDouble(r -> r.get(ms).volts).toArray()));
      int from = Math.max(0, ms - TIMING_SLACK_MS);
      int to = Math.min(simulated.size(), ms + TIMING_SLACK_MS + 1);
      double[] nearby =
          simulated.subList(from, to).stream().mapToDouble(Sample::position).toArray();
      positionError = Math.max(positionError, distance(phoenix.position, nearby));
    }
    voltErrors.sort(null);
    double[] positions = recording.samples.stream().mapToDouble(Sample::position).toArray();
    double travel =
        Arrays.stream(positions).max().orElse(0) - Arrays.stream(positions).min().orElse(0);
    return new Result(
        voltErrors.get(voltErrors.size() / 2),
        voltErrors.get(voltErrors.size() * 95 / 100),
        // A stuck motor barely moves
        travel < 0.01 ? 0 : positionError / travel);
  }

  /** How far a value is outside the range of some others. */
  private static double distance(double value, double[] others) {
    double min = Arrays.stream(others).min().orElseThrow();
    double max = Arrays.stream(others).max().orElseThrow();
    return Math.max(0, Math.max(min - value, value - max));
  }

  /** Runs our motor. Returns one sample for every {@link #STEP_SECS}. */
  private static List<Sample> run(
      Case test, Recording recording, MotorSimPlant plant, double delay) {
    HAL.initialize();
    TalonFXConfiguration talon = recording.talon;
    double rotorPerUnit =
        talon.Feedback.SensorToMechanismRatio > 0 ? talon.Feedback.SensorToMechanismRatio : 1;
    int motors = test.follower == null ? 1 : 2;
    FastTalonFXSim motor = new FastTalonFXSim(talon, test.motorType, rotorPerUnit, motors, plant);
    List<Sample> result = new ArrayList<>();

    RoboRioSim.setVInVoltage(test.batteryVolts);
    setEnabled(true);
    try {
      int sent = 0;
      int at = 0;
      double end = recording.samples.getLast().time;
      for (double time = 0; time < end; time += STEP_SECS) {
        while (at < recording.samples.size() - 1
            && recording.samples.get(at + 1).time + delay <= time) {
          at++;
        }
        while (sent < recording.samples.get(at).command) {
          motor.setControl(test.commands.get(sent++).request);
        }
        double position = plant.getMechanismPosition();
        double velocity = plant.getMechanismVelocity();
        motor.update(STEP_SECS);
        result.add(
            new Sample(
                time,
                sent,
                position,
                velocity,
                motor.getMotorVoltage(),
                motor.getStatorCurrent(),
                motor.getSupplyCurrent()));
      }
    } finally {
      setEnabled(false);
      RoboRioSim.resetData();
      SimBattery.reset();
    }
    return result;
  }
}
