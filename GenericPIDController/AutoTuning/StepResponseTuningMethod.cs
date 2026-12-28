namespace GenericPIDController.AutoTuning;

/// <summary>
/// Tuning rules that can be applied to a first-order-plus-dead-time model
/// identified from a passive step response.
/// </summary>
public enum StepResponseTuningMethod
{
  IMC,
  Lambda,
  CohenCoon
}

/// <summary>
/// A process model identified from a step response.
/// </summary>
internal sealed record StepResponseModel(double ProcessGain, double TauSeconds, double ThetaSeconds)
{
  public static StepResponseModel Empty { get; } = new(0, 0, 0);
}

/// <summary>
/// Result produced by the optional step-response auto-tuning subsystem.
/// Ki is the integral gain and Kd is the derivative gain expected by PIDController.
/// </summary>
internal sealed record StepResponseTuningResult(
  bool IsValid,
  string Status,
  double EstimatedGain,
  double TauSeconds,
  double ThetaSeconds,
  double LambdaSeconds,
  double RecommendedKp,
  double RecommendedKi,
  double RecommendedKd)
{
  public static StepResponseTuningResult Empty { get; } =
    new(false, "Disabled", 0, 0, 0, 0, 0, 0, 0);

  public static StepResponseTuningResult Rejected(
    string status,
    StepResponseModel model,
    double lambdaSeconds)
    => new(false, status, model.ProcessGain, model.TauSeconds, model.ThetaSeconds,
      lambdaSeconds, 0, 0, 0);
}
