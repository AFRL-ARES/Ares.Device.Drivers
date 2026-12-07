namespace GenericPIDController.AutoTuning;

internal static class StepResponseTuningCalculator
{
  public static (double Kp, double Ki, double Kd) Calculate(
    StepResponseModel model,
    double lambdaSeconds,
    StepResponseTuningMethod method)
  {
    return method switch
    {
      StepResponseTuningMethod.IMC or StepResponseTuningMethod.Lambda => CalculateImc(model, lambdaSeconds),
      StepResponseTuningMethod.CohenCoon => CalculateCohenCoon(model),
      _ => throw new ArgumentOutOfRangeException(nameof(method), method, "Unsupported step-response tuning method.")
    };
  }

  private static (double Kp, double Ki, double Kd) CalculateImc(
    StepResponseModel model,
    double lambdaSeconds)
  {
    var controllerGain = model.TauSeconds / (model.ProcessGain * (lambdaSeconds + model.ThetaSeconds));
    var integralTime = model.TauSeconds + model.ThetaSeconds / 2;
    return (controllerGain, controllerGain / integralTime, 0);
  }

  private static (double Kp, double Ki, double Kd) CalculateCohenCoon(StepResponseModel model)
  {
    var ratio = model.ThetaSeconds / model.TauSeconds;
    var controllerGain = (1 / model.ProcessGain)
      * (model.TauSeconds / model.ThetaSeconds)
      * (4.0 / 3.0 + ratio / 4.0);
    var integralTime = model.ThetaSeconds
      * (32 + 6 * ratio) / (13 + 8 * ratio);
    var derivativeTime = model.ThetaSeconds
      * 4 / (11 + 2 * ratio);

    return (controllerGain, controllerGain / integralTime, controllerGain * derivativeTime);
  }
}
