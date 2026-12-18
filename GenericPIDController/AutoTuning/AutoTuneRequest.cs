using GenericPIDController.AutoTuning;

namespace GenericPIDController;

public sealed record AutoTuneRequest(
  double BaselineOutput,
  double OutputStep,
  double LambdaSeconds,
  double MaximumDurationSeconds,
  double MinimumResponseDurationSeconds,
  double SettledSlopeTolerance,
  int RequiredSettledSamples,
  bool ApplyGains)
{
  public static AutoTuneRequest Default { get; } =
    new(0, 10, 3, 900, 60, 0.02, 5, false);
}
