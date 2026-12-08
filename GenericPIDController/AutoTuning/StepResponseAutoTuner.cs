namespace GenericPIDController.AutoTuning;

/// <summary>
/// Runs an active step-response experiment independently of the PID calculation.
/// A settled baseline is established before a step is applied, so the identified
/// process gain reflects the output change the actuator actually receives.
/// </summary>
internal sealed class StepResponseAutoTuner
{
  private const int MinimumResponseSamples = 6;
  private const double MaximumGainScale = 100;
  private double _configuredKp;
  private double _configuredKi;
  private double _configuredKd;
  private Experiment? _experiment;

  public StepResponseAutoTuner(double configuredKp, double configuredKi, double configuredKd)
    => UpdateConfiguredGains(configuredKp, configuredKi, configuredKd);

  public bool IsActive => _experiment is not null;
  public bool CanStart { get; private set; } = true;
  public int SampleCount => _experiment?.ResponseSamples.Count ?? _experiment?.BaselineSamples.Count ?? 0;
  public double? ForcedOutput => _experiment?.ForcedOutput;
  public string Phase => _experiment?.Phase.ToString() ?? "Idle";
  public StepResponseTuningResult LastResult { get; private set; } = StepResponseTuningResult.Empty;

  public void UpdateConfiguredGains(double kp, double ki, double kd)
    => (_configuredKp, _configuredKi, _configuredKd) = (kp, ki, kd);

  public void Reset()
  {
    _experiment = null;
    CanStart = true;
    LastResult = StepResponseTuningResult.Empty;
  }

  public StepResponseTuningResult? Start(double baselineOutput, double outputStep, double minOutput, double maxOutput)
  {
    var excitationOutput = Clamp(baselineOutput + outputStep, minOutput, maxOutput);
    if(Math.Abs(excitationOutput - baselineOutput) <= 1e-9)
      return Complete(StepResponseTuningResult.Rejected("OutputStepClamped", StepResponseModel.Empty, 0));

    _experiment = new Experiment(baselineOutput, excitationOutput);
    return null;
  }

  /// <summary>Records a sample and returns the output that must be held, if any.</summary>
  public StepResponseTuningResult? Observe(
    double measurement,
    double deltaSeconds,
    StepResponseAutoTuneOptions options,
    double lambdaSeconds,
    StepResponseTuningMethod method)
  {
    if(_experiment is null)
      return null;

    _experiment.AgeSeconds += deltaSeconds;
    if(_experiment.AgeSeconds >= options.MaximumDurationSeconds)
      return Complete(StepResponseTuningResult.Rejected("TimedOut", StepResponseModel.Empty, lambdaSeconds));

    var sample = new ResponseSample(_experiment.AgeSeconds, measurement);
    if(_experiment.Phase == ExperimentPhase.Baseline)
    {
      _experiment.BaselineSamples.Add(sample);
      if(!CanAccept(_experiment.BaselineSamples, options))
        return null;

      _experiment.BaselineMeasurement = _experiment.BaselineSamples[^1].Measurement;
      _experiment.ResponseStartSeconds = _experiment.AgeSeconds;
      _experiment.Phase = ExperimentPhase.Response;
      return null;
    }

    _experiment.ResponseSamples.Add(new ResponseSample(_experiment.AgeSeconds - _experiment.ResponseStartSeconds, measurement));
    if(!CanAccept(_experiment.ResponseSamples, options))
      return null;

    var result = TryTune(_experiment, lambdaSeconds, method);
    return result is null ? null : Complete(result);
  }

  private static bool CanAccept(IReadOnlyList<ResponseSample> samples, StepResponseAutoTuneOptions options)
    => samples.Count >= MinimumResponseSamples
      && samples[^1].AgeSeconds >= options.MinimumResponseDurationSeconds
      && HasSettled(samples, options.RequiredSettledSamples, options.SettledSlopeTolerancePerSecond);

  private StepResponseTuningResult? TryTune(Experiment experiment, double lambdaSeconds, StepResponseTuningMethod method)
  {
    var samples = experiment.ResponseSamples;
    var finalResponse = samples[^1].Measurement - experiment.BaselineMeasurement;
    var outputStep = experiment.ExcitationOutput - experiment.BaselineOutput;
    if(Math.Abs(finalResponse) <= 1e-9 || Math.Sign(finalResponse) != Math.Sign(outputStep))
      return null;

    var processGain = finalResponse / outputStep;
    var threshold = Math.Abs(finalResponse) * 0.05;
    var theta = samples.FirstOrDefault(s => Math.Abs(s.Measurement - experiment.BaselineMeasurement) >= threshold)?.AgeSeconds ?? 0;
    var target63 = experiment.BaselineMeasurement + finalResponse * 0.632;
    var crossing = samples.FirstOrDefault(s => outputStep > 0 ? s.Measurement >= target63 : s.Measurement <= target63);
    if(crossing is null || Math.Abs(processGain) <= 1e-12 || !double.IsFinite(processGain))
      return null;

    var tau = crossing.AgeSeconds - theta;
    if(tau <= 0 || !double.IsFinite(tau))
      return null;

    var model = new StepResponseModel(processGain, tau, theta);
    if(method == StepResponseTuningMethod.CohenCoon && theta <= 0)
      return StepResponseTuningResult.Rejected("InsufficientDeadTime", model, lambdaSeconds);

    var safeLambda = Math.Max(lambdaSeconds, Math.Max(tau, theta));
    var gains = StepResponseTuningCalculator.Calculate(model, safeLambda, method);
    if(!double.IsFinite(gains.Kp) || !double.IsFinite(gains.Ki) || !double.IsFinite(gains.Kd)
      || Math.Abs(gains.Kp) > GainLimit(_configuredKp) || Math.Abs(gains.Ki) > GainLimit(_configuredKi)
      || Math.Abs(gains.Kd) > GainLimit(_configuredKd))
      return StepResponseTuningResult.Rejected("GainsUnsafe", model, safeLambda);

    return new StepResponseTuningResult(true, "Tuned", processGain, tau, theta, safeLambda, gains.Kp, gains.Ki, gains.Kd);
  }

  private StepResponseTuningResult Complete(StepResponseTuningResult result)
  {
    _experiment = null;
    CanStart = false;
    LastResult = result;
    return result;
  }

  private static bool HasSettled(IReadOnlyList<ResponseSample> samples, int required, double tolerance)
  {
    if(samples.Count < required + 1)
      return false;
    for(var i = samples.Count - required; i < samples.Count; i++)
    {
      var previous = samples[i - 1];
      var current = samples[i];
      if(current.AgeSeconds <= previous.AgeSeconds
        || Math.Abs((current.Measurement - previous.Measurement) / (current.AgeSeconds - previous.AgeSeconds)) > tolerance)
        return false;
    }
    return true;
  }

  private static double GainLimit(double configuredGain) 
    => Math.Max(1, Math.Abs(configuredGain) * MaximumGainScale);
  
  private static double Clamp(double value, double minimum, double maximum) 
    => Math.Min(Math.Max(value, minimum), maximum);

  private sealed class Experiment(double baselineOutput, double excitationOutput)
  {
    public ExperimentPhase Phase { get; set; } = ExperimentPhase.Baseline;
    public double BaselineOutput { get; } = baselineOutput;
    public double ExcitationOutput { get; } = excitationOutput;
    public double ForcedOutput => Phase == ExperimentPhase.Baseline ? BaselineOutput : ExcitationOutput;
    public double AgeSeconds { get; set; }
    public double ResponseStartSeconds { get; set; }
    public double BaselineMeasurement { get; set; }
    public List<ResponseSample> BaselineSamples { get; } = new();
    public List<ResponseSample> ResponseSamples { get; } = new();
  }

  private enum ExperimentPhase { Baseline, Response }
  private sealed record ResponseSample(double AgeSeconds, double Measurement);
}