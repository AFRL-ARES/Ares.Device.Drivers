# Generic PID Controller

`GenericPIDController` is a software PID device intended for processes where the caller owns sampling, scheduling, and application of the returned actuator command. It supports bounded PID control, derivative filtering, optional practical input/output resolution, and active step-response auto-tuning.

## PID behavior

The controller uses the following parallel PID form:

```text
output = Kp × error + Ki × integral(error) + Kd × derivative
error = setpoint - measurement
derivative = -d(measurement)/dt
```

Derivative is calculated from the measurement rather than the setpoint, which avoids derivative kick when the setpoint changes. The output is clamped to `MinOutput` and `MaxOutput`. Conditional integration prevents the integral term from winding up further when output saturation would be worsened.

`Calculate` receives a setpoint, measurement, and positive elapsed duration. The ARES `Calculate` command exposes its external arguments in this order:

```text
Measurement, Setpoint, StartTime, EndTime
```

The device command maps them internally to the PID calculation in the correct order.

## Core settings

| Setting | Meaning |
| --- | --- |
| `Kp` | Proportional gain. |
| `Ki` | Integral gain, in output per error-second. |
| `Kd` | Derivative gain, in output per error-per-second. |
| `MinOutput`, `MaxOutput` | Inclusive actuator-output limits. |
| `DerivativeFilterCoefficient` | Exponential filter weight for the newest derivative sample. `1` is unfiltered; `0` retains the prior filtered derivative. |
| `InputResolution` | Setpoint and measurement increment. `0` retains full numeric precision. |
| `OutputResolution` | Actuator-command increment. `0` retains full numeric precision. |

Use resolution settings to model real device precision while retaining `double` arithmetic internally. For example, a thermal controller may use:

```text
InputResolution = 0.1     # °C
OutputResolution = 0.1    # percent laser power
```

Output quantization is applied after PID calculation and output clamping. Input quantization is applied before error, derivative, and tuning calculations.

## Active step-response auto-tuning

Auto-tuning is an explicit active experiment; it does not passively watch ordinary PID output. Enable it with `EnableAutoTuning` or the corresponding device command. The regular PID integral and derivative states are frozen while the tuner forces its output.

The tuning sequence is:

1. **Establish baseline** — hold `AutoTuneBaselineOutput` and wait for the measurement to settle.
2. **Apply excitation** — hold `AutoTuneBaselineOutput + AutoTuneOutputStep`, clamped to output limits.
3. **Collect response** — record measurement samples until the response satisfies minimum-duration and settling rules.
4. **Identify model** — estimate first-order-plus-dead-time process gain `K`, time constant `τ`, and dead time `θ`.
5. **Calculate gains** — apply the selected tuning rule.
6. **Transfer control** — if configured, apply valid gains and initialize the integral state for a bumpless transfer from the forced tuning output to normal PID control.

The state includes the tuning phase, forced output, sample count, identified process parameters, recommended gains, and status.

### Auto-tune settings

| Setting | Meaning |
| --- | --- |
| `AutoTuneMethod` | `IMC`, `Lambda`, or `CohenCoon`. |
| `AutoTuneBaselineOutput` | Output held while establishing a stable pre-step operating point. |
| `AutoTuneOutputStep` | Signed output change applied after the baseline is stable. Must be nonzero. |
| `AutoTuneLambdaSeconds` | Desired conservative closed-loop time constant used by IMC/Lambda tuning. |
| `AutoTuneMaximumDurationSeconds` | Timeout for the full experiment, including baseline and response phases. |
| `AutoTuneMinimumResponseDurationSeconds` | Minimum time the excitation is held before a response can be accepted. |
| `AutoTuneSettledSlopeTolerance` | Maximum absolute measurement change per second considered settled. |
| `AutoTuneRequiredSettledSamples` | Consecutive settled samples required before completing the baseline or response phase. |
| `AutoTuneApplyGains` | When `true`, valid recommended gains become the active gains. When `false`, recommendations are reported only. |

The effective settling tolerance is never tighter than one configured input-resolution increment per sampling interval. This prevents a resolution-limited signal from being rejected solely because it cannot show a smaller change.

### Choosing baseline, step, and duration

The baseline must represent the output actually delivered before the step. Do not treat an uncommanded actuator output as though it were a nonzero baseline. For the included laser-thermal simulation, a conservative initial configuration is:

```text
AutoTuneBaselineOutput = 0
AutoTuneOutputStep = 10
AutoTuneMaximumDurationSeconds = 900
AutoTuneMinimumResponseDurationSeconds = 60
AutoTuneSettledSlopeTolerance = 0.02
AutoTuneRequiredSettledSamples = 5
AutoTuneApplyGains = false
```

Start with `AutoTuneApplyGains = false` in an unfamiliar process. Review the estimated model and recommended gains, then repeat with automatic application enabled when the result is credible.

A step that is too small can be obscured by noise; a step that is too large can exceed process limits or invalidate a linear model assumption. The caller or surrounding automation remains responsible for process-specific interlocks and safety limits.

## Tuning methods

### IMC and Lambda

In the current implementation, `IMC` and `Lambda` use the same first-order-plus-dead-time calculation:

```text
Kp = τ / (K × (λ + θ))
Ki = Kp / (τ + θ / 2)
Kd = 0
```

The practical difference is the selected `AutoTuneLambdaSeconds` value. Larger lambda gives lower gains, slower output changes, reduced overshoot, and better robustness. Smaller lambda is faster but more aggressive.

The controller uses a conservative effective lambda:

```text
effective lambda = max(configured lambda, τ, θ)
```

Consequently, lowering configured lambda below the identified process time constant may not change gains materially. For slow thermal systems, IMC/Lambda is the recommended default because it generally produces smooth, low-overshoot behavior.

### Cohen–Coon

Cohen–Coon uses the identified `K`, `τ`, and `θ` to calculate a full PID recommendation. It requires measurable dead time and is rejected when a usable dead-time estimate is unavailable.

Cohen–Coon is generally more aggressive than IMC/Lambda. In the virtual laser-thermal plant it produced a substantially faster rise but approximately 13 °C overshoot above a 100 °C target, followed by a long recovery. It remains useful as a generic option, but should be evaluated with `AutoTuneApplyGains = false` first and used with process-appropriate safety limits.

### Not currently implemented

Ziegler–Nichols ultimate-cycle and Tyreus–Luyben tuning are not included in this step-response subsystem. They require a separate relay/ultimate-cycle experiment to identify ultimate gain and oscillation period, rather than the `K`, `τ`, and `θ` model identified here.

## Thermal-process guidance

For slow thermal plants, do not wait for the process to settle after every ordinary PID output update. PID control is meant to continuously correct error. Instead, use conservative tuning, an appropriate sampling cadence, practical output resolution, and—when needed—application-level output slew limits or setpoint ramps.

A typical workflow is:

1. Reset and stabilize the process.
2. Run active tuning from a safe baseline with gain application disabled.
3. Inspect the tuning state/result and confirm the identified response is credible.
4. Select IMC/Lambda for conservative thermal control; start with a lambda comparable to or greater than the thermal time constant.
5. Re-run with automatic gain application enabled, or enter reviewed gains manually.
6. Test under safety interlocks and use a fresh process reset for each comparison.

## Commands

| Command | Description |
| --- | --- |
| `Calculate` | Calculate one PID output from a measurement, setpoint, and timestamp interval. |
| `EnableAutoTuning` | Arm one active step-response tuning experiment. |
| `DisableAutoTuning` | Disable tuning and stop forcing tuning output. |
| `ResetAutoTunedGains` | Restore active gains to configured gains. |
| `GetGains` | Return configured and active gains, selected tuning method, and tuning-enabled state. |
| `Reset` | Clear PID and auto-tuning runtime state. |

## Notes

- Reset, settings updates, activation, and safe mode clear the current tuning experiment.
- A timed-out or rejected tuning experiment returns to the configured tuning baseline output.
- Floating-point log artifacts such as `30.200000000000003` represent the configured quantized actuator command (`30.2` in this example). Format values to the number of decimal places implied by `OutputResolution` in user-facing logs or UI.
