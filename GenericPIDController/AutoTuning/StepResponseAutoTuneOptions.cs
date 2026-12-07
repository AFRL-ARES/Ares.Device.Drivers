namespace GenericPIDController.AutoTuning;

/// <summary>
/// Configures completion criteria for an active step-response experiment.
/// Measurement units are deliberately not assumed by the generic controller.
/// </summary>
internal sealed record StepResponseAutoTuneOptions(
  double MaximumDurationSeconds,
  double MinimumResponseDurationSeconds,
  double SettledSlopeTolerancePerSecond,
  int RequiredSettledSamples)
{
  public static StepResponseAutoTuneOptions Default { get; } = new(
    MaximumDurationSeconds: 300,
    MinimumResponseDurationSeconds: 60,
    SettledSlopeTolerancePerSecond: 0.02,
    RequiredSettledSamples: 5);
}
