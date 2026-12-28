# Generic PID Controller

A bounded software PID controller with optional, explicitly started active step-response auto-tuning. The caller owns scheduling, measurement acquisition, and application of the returned output.

## Persistent settings

The device manifest contains persistent controller configuration only:

- `Kp`, `Ki`, `Kd`
- `MinOutput`, `MaxOutput`
- `DerivativeFilterCoefficient`
- `AutoTuneMethod` — dropdown containing `IMC`, `Lambda`, and `CohenCoon`
- `InputResolution`, `OutputResolution`

Auto-tuning experiment parameters are supplied at runtime to `StartAutoTuning`; they are not persistent device settings.

## PID calculation

```text
error = setpoint - measurement
output = Kp × error + Ki × integral(error) + Kd × derivative
```

The derivative is calculated from the measurement, preventing derivative kick when the setpoint changes. Output is clamped to configured limits and conditionally integrated to prevent further windup during saturation.

`InputResolution` and `OutputResolution` may be zero to preserve full numeric precision. Otherwise input values are quantized before PID calculations and output is quantized at the actuator boundary.

The ARES `Calculate` command accepts external arguments in this order:

```text
Measurement, Setpoint, StartTime, EndTime
```

The command maps these to the controller's setpoint, measurement, and elapsed duration internally.

## Auto-tuning lifecycle

Auto-tuning has two separate concepts:

- `AutoTuningEnabled` is the user permission/arming setting. Enabling it does not start an experiment.
- `AutoTuneMethod` is selected persistently from the device settings dropdown; it is not repeated in the runtime command.
- `AutoTunePhase` and `AutoTuneStatus` describe the current experiment.

Use this sequence:

1. Call `StartAutoTuning` with a runtime request.
3. Continue calling `Calculate`; the tuner holds its baseline and excitation outputs.
4. On completion, timeout, or rejection, normal PID control resumes.
5. If `ApplyGains` is true, valid tuned gains become active; otherwise the result is reported without changing active gains.

A completed or rejected experiment does not silently restart. A new experiment requires another explicit `StartAutoTuning` command.

### `StartAutoTuning` parameters

| Parameter | Description |
| --- | --- |
| `BaselineOutput` | Output held while establishing a stable baseline. |
| `OutputStep` | Signed output step applied after baseline stabilization. |
| `LambdaSeconds` | Conservative closed-loop time constant for IMC/Lambda. |
| `MaximumDurationSeconds` | Full experiment timeout. |
| `MinimumResponseDurationSeconds` | Minimum excitation hold time before accepting a response. |
| `SettledSlopeTolerance` | Maximum absolute measurement rate considered settled. |
| `RequiredSettledSamples` | Consecutive settled samples required. |
| `ApplyGains` | Whether valid recommended gains replace active gains. |

Example request for the virtual thermal plant:

```text
StartAutoTuning:
  BaselineOutput = 0
  OutputStep = 10
  LambdaSeconds = 120
  MaximumDurationSeconds = 900
  MinimumResponseDurationSeconds = 60
  SettledSlopeTolerance = 0.02
  RequiredSettledSamples = 5
  ApplyGains = false
```

The active experiment is isolated from regular PID state. On successful gain application, the integral state is initialized for bumpless transfer from the held tuning output to normal PID control.

## Tuning methods

### IMC and Lambda

These currently use the same implementation:

```text
Kp = τ / (K × (λ + θ))
Ki = Kp / (τ + θ / 2)
Kd = 0
```

Larger lambda produces lower gains, a slower response, and less overshoot. For the simulated thermal plant, IMC/Lambda is the recommended default. A lambda around `60–120` seconds produced slow but well-damped behavior near 100 °C.

### Cohen–Coon

Cohen–Coon uses the identified first-order-plus-dead-time model and is more aggressive. In the virtual thermal plant it reached the target faster but produced approximately 13 °C of overshoot and a long recovery. Test it first with `ApplyGains = false`, and use appropriate process safety limits before applying it.

Ziegler–Nichols ultimate-cycle and Tyreus–Luyben are not implemented in the step-response subsystem; they require a relay/ultimate-cycle experiment.

## Commands

- `StartAutoTuning`: start one active experiment using runtime parameters.
- `DisableAutoTuning`: disable auto-tuning and cancel a running experiment.
- `ResetAutoTunedGains`: restore active gains to configured gains.
- `GetGains`: return configured and active gains.
- `Calculate`: calculate one PID output.
- `Reset`: clear PID and tuning runtime state.

Floating-point display artifacts such as `37.00000000000004` are representation details of `double`; format values at the logging/UI boundary according to output resolution.
