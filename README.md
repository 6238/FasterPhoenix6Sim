# FasterPhoenix6Sim

A simulated TalonFX that runs as fast as your computer can, checked against Phoenix 6's own
simulation.

Phoenix's simulation runs the real TalonFX firmware, but it keeps its own clock, so it only runs in
real time. That makes simulation tests slow and a little different every run. FasterPhoenix6Sim
copies what a TalonFX does with a request (PID, Motion Magic, current limits, soft limits, neutral
mode, the battery) in plain Java. A 15-second autonomous can be tested in under a second, and gives
the same answer every time.

Not affiliated with or endorsed by CTR Electronics.

## Install

In VS Code, run **WPILib: Manage Vendor Libraries → Install new library (online)** and paste:

```
https://6238.github.io/FasterPhoenix6Sim/FasterPhoenix6Sim.json
```

It needs Phoenix 6. Version 0.1.0 is built for WPILib 2027 alpha-7 and Phoenix 26.70.0-alpha-2.

## Use

`FastTalonFXSim` is a TalonFX and the mechanism it turns. Send it the same requests as a real one:

```java
var config = new TalonFXConfiguration();
config.Feedback.SensorToMechanismRatio = 3;

var sim = new FastTalonFXSim(
    config, MotorType.KrakenX60, JointSim.roller(DCMotor.getKrakenX60(1), 3, 0.002));

sim.setControl(new VoltageOut(6).withEnableFOC(false));
sim.update(); // once a robot loop, or sim.update(0.02)
double speed = sim.getVelocity(); // mechanism rotations per second
```

It supports `DutyCycleOut`, `VoltageOut`, `TorqueCurrentFOC`, `PositionVoltage`,
`VelocityVoltage`, `MotionMagicVoltage`, `MotionMagicVelocityVoltage`, `NeutralOut`, `CoastOut`
and `StaticBrake`, with Slot 0. Anything else throws, so you find out right away.

Left out: kI, slots 1 and 2, the lower supply current limit, Motion Magic Expo, and CAN delay.

### Mechanisms

A `MotorSimPlant` is whatever the motor turns. `JointSim` is a fast one:

```java
JointSim.elevator(DCMotor.getKrakenX60(2), rotorRotationsPerMeter, massKg, maxHeightMeters);
JointSim.arm(gearbox, gearRatio, massKg, lengthMeters, horizontal, min, max, start);
JointSim.roller(gearbox, gearRatio, moiKgM2);
```

`MotorSimPlant.elevator(...)`, `.arm(...)`, `.flywheel(...)` and `.dcMotor(...)` wrap WPILib's
physics simulations instead.

### Battery

Every motor draws from one `SimBattery`, like YAMS's BatterySim. The voltage drops by 20 mΩ times
the total current, so a hard-working drivetrain slows everything else down:

```java
SimBattery.start();     // in simulationInit
SimBattery.update();    // in simulationPeriodic, after the motors
SimBattery.addLoad(() -> intakeAmps); // anything else that draws current
SimBattery.enableDischarge(18, 12.9, 0.020); // optional: run it down over a match
```

Until `start()`, motors use whatever `RoboRioSim` says.

### Phoenix's own simulation

When you want the real firmware, `PhoenixTalonFXSim` connects a real `TalonFX` to a plant:

```java
var sim = new PhoenixTalonFXSim(motor, config, MotorType.KrakenX60, plant)
    .withFollower(follower, MotorAlignmentValue.Opposed);
```

It steps the plant every 2 ms on its own thread, so highly geared arms don't shake from a stale
velocity. It also gives a coasting motor its own back-EMF. Phoenix reports 0 V while coasting, and a
plant given 0 V brakes.

### FOC

Voltage requests use the motor's normal constants unless `EnableFOC` is on, which needs Phoenix Pro.
`TorqueCurrentFOC` always uses FOC. Without FOC, Phoenix limits stator current gently, starting at
about 0.025 Ω × limit × battery / 12 V of headroom and reaching the full limit only while stalled or
braking. The model copies that.

## How close is it?

`MotorCalibrationTest` runs 33 cases — swerve drive and steering, a two-motor elevator, arms,
rollers, a Kraken X44, stalls, coasting, soft limits, a low battery — and compares them against
recordings of Phoenix's simulation:

- **Volts:** shown the same positions, does the model pick the same volts as Phoenix?
- **Motion:** left alone, does it move the same way?

Usually the model is within 0.1 V of Phoenix, and 95% of the time within 1 V. Motion Magic can be
up to 5 V off for a moment, because Phoenix's profile runs a few milliseconds early or late, but the
motion stays within 5%.

Phoenix's simulation runs in real time and takes a random 1 to 15 ms to act on each command, so it
doesn't always agree with itself. Each case is recorded 3 times and has to match at least 2.

```
./gradlew test                          # checks the recordings, in seconds
./gradlew recordMotors                  # records Phoenix again, about 10 minutes
./gradlew recordMotors -Ponly=rollerSpin,driveBrake
```

Record again after updating Phoenix. Close other programs first.

## Publishing

Push a tag like `v0.1.1`. The Publish workflow builds it and adds it to the `gh-pages` branch,
which GitHub Pages serves. Bump `version` in `build.gradle` and `FasterPhoenix6Sim.json` first.
