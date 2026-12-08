using GenericPIDController.AutoTuning;

namespace GenericPIDController;

public sealed record AutoTuneRequest(
  StepResponseTuningMethod Method,
  double BaselineOutput,
  double OutputStep,
  double LambdaSeconds,
  double MaximumDurationSeconds,
  double MinimumResponseDurationSeconds,
  double SettledSlopeTolerance,
  int RequiredSettledSamples,
  bool ApplyGains)
{
  public static AutoTuneRequest Default { get; } = new(
    StepResponseTuningMethod.IMC, 0, 10, 3, 900, 60, 0.02, 5, false);
}
