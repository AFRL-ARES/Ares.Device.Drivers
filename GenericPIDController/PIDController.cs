using Ares.Datamodel;
using Ares.Datamodel.Device;
using GenericPIDController.AutoTuning;
using Ares.Datamodel.Extensions;
using Ares.Datamodel.Factories;
using Ares.Device;
using Google.Protobuf.WellKnownTypes;
using Microsoft.Extensions.Logging;
using System.Reactive.Linq;
using System.Reactive.Subjects;

namespace GenericPIDController;

/// <summary>
/// A reusable, bounded PID controller with optional passive step-response auto-tuning.
/// The caller owns scheduling, measurement acquisition, and application of the
/// returned output. Auto-tuning only analyzes samples supplied through Calculate.
/// </summary>
public sealed class PIDController : AresDevice, IPIDController
{
  public const string KpSettingKey = "Kp";
  public const string KiSettingKey = "Ki";
  public const string KdSettingKey = "Kd";
  public const string MinOutputSettingKey = "MinOutput";
  public const string MaxOutputSettingKey = "MaxOutput";
  public const string DerivativeFilterCoefficientSettingKey = "DerivativeFilterCoefficient";
  public const string AutoTuneLambdaSecondsSettingKey = "AutoTuneLambdaSeconds";
  public const string AutoTuneMethodSettingKey = "AutoTuneMethod";
  public const string AutoTuneBaselineOutputSettingKey = "AutoTuneBaselineOutput";
  public const string AutoTuneOutputStepSettingKey = "AutoTuneOutputStep";
  public const string InputResolutionSettingKey = "InputResolution";
  public const string OutputResolutionSettingKey = "OutputResolution";
  public const string AutoTuneMaximumDurationSecondsSettingKey = "AutoTuneMaximumDurationSeconds";
  public const string AutoTuneMinimumResponseDurationSecondsSettingKey = "AutoTuneMinimumResponseDurationSeconds";
  public const string AutoTuneSettledSlopeToleranceSettingKey = "AutoTuneSettledSlopeTolerance";
  public const string AutoTuneRequiredSettledSamplesSettingKey = "AutoTuneRequiredSettledSamples";
  public const string AutoTuneApplyGainsSettingKey = "AutoTuneApplyGains";

  private const double DefaultDerivativeFilterCoefficient = 1;
  private const double DefaultAutoTuneLambdaSeconds = 3;
  private const double DefaultAutoTuneBaselineOutput = 0;
  private const double DefaultAutoTuneOutputStep = 10;
  private const double DefaultAutoTuneMaximumDurationSeconds = 300;
  private const double DefaultAutoTuneMinimumResponseDurationSeconds = 60;
  private const double DefaultAutoTuneSettledSlopeTolerance = 0.02;
  private const int DefaultAutoTuneRequiredSettledSamples = 5;
  private const StepResponseTuningMethod DefaultAutoTuneMethod = StepResponseTuningMethod.IMC;
  private const double MaximumIntegralMagnitude = double.MaxValue / 4;

  private readonly ILogger _logger;
  private readonly BehaviorSubject<AresStruct> _stateSubject = new(new AresStruct());
  private readonly object _sync = new();
  private readonly object _publicationGate = new();

  private double? _latestCalculatedValue;
  private double? _previousCalculatedValue;
  private Duration? _latestTimeDelta;
  private double? _latestSetpoint;
  private double? _latestMeasurement;
  private double _integral;
  private double _filteredDerivative;
  private bool _hasDerivative;
  private bool _settingsAreValid;
  private bool _disposed;

  private double _configuredKp;
  private double _configuredKi;
  private double _configuredKd;
  private double _autoTuneLambdaSeconds = DefaultAutoTuneLambdaSeconds;
  private double _autoTuneBaselineOutput = DefaultAutoTuneBaselineOutput;
  private double _autoTuneOutputStep = DefaultAutoTuneOutputStep;
  private double _inputResolution;
  private double _outputResolution;
  private double _autoTuneMaximumDurationSeconds = DefaultAutoTuneMaximumDurationSeconds;
  private double _autoTuneMinimumResponseDurationSeconds = DefaultAutoTuneMinimumResponseDurationSeconds;
  private double _autoTuneSettledSlopeTolerance = DefaultAutoTuneSettledSlopeTolerance;
  private int _autoTuneRequiredSettledSamples = DefaultAutoTuneRequiredSettledSamples;
  private double _elapsedSeconds;
  private bool _autoTuneApplyGains = true;
  private bool _autoTuningEnabled;
  private string _autoTuneStatus = "Disabled";
  private StepResponseTuningMethod _autoTuneMethod = DefaultAutoTuneMethod;
  private readonly StepResponseAutoTuner _stepResponseAutoTuner;

  public PIDController(DeviceConnectionInfo connectionInfo, ILogger logger) : base(connectionInfo)
  {
    _logger = logger ?? throw new ArgumentNullException(nameof(logger));
    _settingsAreValid = TryApplySettings(connectionInfo.DeviceSettings, out var error);
    _stepResponseAutoTuner = new StepResponseAutoTuner(_configuredKp, _configuredKi, _configuredKd);

    if(!_settingsAreValid)
      _logger.LogWarning("PID controller settings are invalid: {Error}", error);

    Type = "Generic PID Controller";
    Description = "A software PID controller with output limits and optional active step-response auto-tuning.";
    HardwareIdentity = "GenericPIDController";
    Version = "1.0.0";

    SettingSchema
      .AddEntry(KpSettingKey, AresDataType.Number, false)
      .AddEntry(KiSettingKey, AresDataType.Number, false)
      .AddEntry(KdSettingKey, AresDataType.Number, false)
      .AddEntry(MinOutputSettingKey, AresDataType.Number, false)
      .AddEntry(MaxOutputSettingKey, AresDataType.Number, false)
      .AddEntry(DerivativeFilterCoefficientSettingKey, AresDataType.Number, true)
      .AddEntry(AutoTuneLambdaSecondsSettingKey, AresDataType.Number, true)
      .AddEntry(AutoTuneMethodSettingKey, AresDataType.String, true, System.Enum.GetNames<StepResponseTuningMethod>())
      .AddEntry(AutoTuneBaselineOutputSettingKey, AresDataType.Number, true)
      .AddEntry(AutoTuneOutputStepSettingKey, AresDataType.Number, true)
      .AddEntry(InputResolutionSettingKey, AresDataType.Number, true)
      .AddEntry(OutputResolutionSettingKey, AresDataType.Number, true)
      .AddEntry(AutoTuneMaximumDurationSecondsSettingKey, AresDataType.Number, true)
      .AddEntry(AutoTuneMinimumResponseDurationSecondsSettingKey, AresDataType.Number, true)
      .AddEntry(AutoTuneSettledSlopeToleranceSettingKey, AresDataType.Number, true)
      .AddEntry(AutoTuneRequiredSettledSamplesSettingKey, AresDataType.Number, true)
      .AddEntry(AutoTuneApplyGainsSettingKey, AresDataType.Boolean, true);

    StateSchema
      .AddEntry("Setpoint", AresDataType.Number, false)
      .AddEntry("Measurement", AresDataType.Number, false)
      .AddEntry("Error", AresDataType.Number, false)
      .AddEntry("Output", AresDataType.Number, false)
      .AddEntry("Integral", AresDataType.Number, false)
      .AddEntry("Derivative", AresDataType.Number, false)
      .AddEntry("TimeDeltaSeconds", AresDataType.Number, false)
      .AddEntry("ConfiguredKp", AresDataType.Number, false)
      .AddEntry("ConfiguredKi", AresDataType.Number, false)
      .AddEntry("ConfiguredKd", AresDataType.Number, false)
      .AddEntry("ActiveKp", AresDataType.Number, false)
      .AddEntry("ActiveKi", AresDataType.Number, false)
      .AddEntry("ActiveKd", AresDataType.Number, false)
      .AddEntry("AutoTuningEnabled", AresDataType.Boolean, false)
      .AddEntry("AutoTuneMethod", AresDataType.String, false)
      .AddEntry("AutoTuneStatus", AresDataType.String, false)
      .AddEntry("AutoTunePhase", AresDataType.String, false)
      .AddEntry("AutoTuneExcitationOutput", AresDataType.Number, false)
      .AddEntry("AutoTuneSampleCount", AresDataType.Number, false)
      .AddEntry("AutoTuneEstimatedGain", AresDataType.Number, false)
      .AddEntry("AutoTuneEstimatedTauSeconds", AresDataType.Number, false)
      .AddEntry("AutoTuneEstimatedThetaSeconds", AresDataType.Number, false)
      .AddEntry("AutoTuneRecommendedKp", AresDataType.Number, false)
      .AddEntry("AutoTuneRecommendedKi", AresDataType.Number, false)
      .AddEntry("AutoTuneRecommendedKd", AresDataType.Number, false);

    StateStream = _stateSubject.AsObservable();
    _stateSubject.OnNext(CreateInitialState());
  }

  public override IObservable<AresStruct> StateStream { get; }

  private double Kp { get; set; }
  private double Ki { get; set; }
  private double Kd { get; set; }
  private double MinOutput { get; set; }
  private double MaxOutput { get; set; }
  private double DerivativeFilterCoefficient { get; set; } = DefaultDerivativeFilterCoefficient;

  public bool AutoTuningEnabled
  {
    get
    {
      lock(_sync)
        return _autoTuningEnabled;
    }
  }

  public void EnableAutoTuning()
  {
    AresStruct state;
    lock(_sync)
    {
      ObjectDisposedException.ThrowIf(_disposed, this);
      _autoTuningEnabled = true;
      _autoTuneStatus = "Armed";
      ClearAutoTuneState();
      state = CreateCurrentState();
    }

    PublishState(state);
  }

  public void DisableAutoTuning()
  {
    AresStruct state;
    lock(_sync)
    {
      ObjectDisposedException.ThrowIf(_disposed, this);
      _autoTuningEnabled = false;
      _autoTuneStatus = "Disabled";
      ClearAutoTuneState();
      state = CreateCurrentState();
    }

    PublishState(state);
  }

  public void ResetAutoTunedGains()
  {
    AresStruct state;
    lock(_sync)
    {
      ObjectDisposedException.ThrowIf(_disposed, this);
      Kp = _configuredKp;
      Ki = _configuredKi;
      Kd = _configuredKd;
      ClearControllerState();
      ClearAutoTuneState();
      _autoTuneStatus = _autoTuningEnabled ? "Armed" : "Disabled";
      state = CreateCurrentState();
    }

    PublishState(state);
  }

  public override Task<bool> Activate(CancellationToken ct)
  {
    ObjectDisposedException.ThrowIf(_disposed, this);
    ct.ThrowIfCancellationRequested();

    lock(_sync)
    {
      if(!_settingsAreValid)
      {
        Status = new DeviceOperationalStatus
        {
          OperationalState = OperationalState.Error,
          Message = "PID controller settings are invalid. Configure Kp, Ki, Kd, MinOutput, and MaxOutput."
        };
        return Task.FromResult(false);
      }

      ClearControllerState();
      ClearAutoTuneState();
      _autoTuneStatus = _autoTuningEnabled ? "Armed" : "Disabled";
      Status = new DeviceOperationalStatus
      {
        OperationalState = OperationalState.Active,
        Message = "PID controller is active."
      };
      return Task.FromResult(true);
    }
  }

  public double Calculate(double setpoint, double measurement, Duration timeDelta)
  {
    ArgumentNullException.ThrowIfNull(timeDelta);

    if(!double.IsFinite(setpoint) || !double.IsFinite(measurement))
      throw new ArgumentOutOfRangeException(nameof(measurement), "Setpoint and measurement must be finite numbers.");

    var deltaSeconds = timeDelta.Seconds + timeDelta.Nanos / 1_000_000_000d;
    if(!double.IsFinite(deltaSeconds) || deltaSeconds <= 0 || timeDelta.Nanos is < 0 or >= 1_000_000_000)
      throw new ArgumentOutOfRangeException(nameof(timeDelta), "Time delta must be a positive, normalized duration.");

    AresStruct state;
    double output;
    lock(_sync)
    {
      ObjectDisposedException.ThrowIf(_disposed, this);
      if(!_settingsAreValid)
        throw new InvalidOperationException("PID controller settings are invalid.");

      setpoint = Quantize(setpoint, _inputResolution);
      measurement = Quantize(measurement, _inputResolution);
      _elapsedSeconds += deltaSeconds;

      if(_autoTuningEnabled && _stepResponseAutoTuner.IsActive)
      {
        var autoTuneOutput = ProcessAutoTuneSample(measurement, deltaSeconds, setpoint);
        if(autoTuneOutput.HasValue)
        {
          output = Quantize(autoTuneOutput.Value, _outputResolution);
          _previousCalculatedValue = _latestCalculatedValue;
          _latestCalculatedValue = output;
          _latestSetpoint = setpoint;
          _latestMeasurement = measurement;
          _latestTimeDelta = timeDelta.Clone();
          state = CreateState(setpoint, measurement, setpoint - measurement, output, deltaSeconds, true);
          goto Publish;
        }
      }

      var error = setpoint - measurement;
      if(!double.IsFinite(error))
        throw new ArithmeticException("The PID error exceeded the finite numeric range.");

      var rawDerivative = _latestMeasurement.HasValue ? -(measurement - _latestMeasurement.Value) / deltaSeconds : 0;
      if(!double.IsFinite(rawDerivative))
        throw new ArithmeticException("The PID derivative exceeded the finite numeric range.");

      if(!_hasDerivative)
      {
        _filteredDerivative = rawDerivative;
        _hasDerivative = true;
      }
      else
      {
        _filteredDerivative = DerivativeFilterCoefficient * rawDerivative + (1 - DerivativeFilterCoefficient) * _filteredDerivative;
        if(!double.IsFinite(_filteredDerivative))
          throw new ArithmeticException("The filtered PID derivative exceeded the finite numeric range.");
      }

      var proposedIntegral = _integral + error * deltaSeconds;
      if(!double.IsFinite(proposedIntegral))
        proposedIntegral = Math.CopySign(MaximumIntegralMagnitude, proposedIntegral);
      proposedIntegral = Clamp(proposedIntegral, -MaximumIntegralMagnitude, MaximumIntegralMagnitude);

      var proportionalAndDerivative = Kp * error + Kd * _filteredDerivative;
      if(!double.IsFinite(proportionalAndDerivative))
        throw new ArithmeticException("The PID proportional/derivative term exceeded the finite numeric range.");

      var proposedOutput = proportionalAndDerivative + Ki * proposedIntegral;
      if(double.IsNaN(proposedOutput))
        throw new ArithmeticException("The PID output was not a number.");
      if(double.IsInfinity(proposedOutput))
        proposedOutput = Math.CopySign(double.MaxValue, proposedOutput);

      output = Clamp(proposedOutput, MinOutput, MaxOutput);
      var isSaturatedHigh = proposedOutput > MaxOutput;
      var isSaturatedLow = proposedOutput < MinOutput;
      var integralDirection = Ki * error;
      var integrationMovesOutputDown = integralDirection < 0;
      var integrationMovesOutputUp = integralDirection > 0;
      if(Ki != 0 && (!isSaturatedHigh && !isSaturatedLow
        || isSaturatedHigh && integrationMovesOutputDown
        || isSaturatedLow && integrationMovesOutputUp))
      {
        _integral = proposedIntegral;
        output = Clamp(proportionalAndDerivative + Ki * _integral, MinOutput, MaxOutput);
      }

      if(!double.IsFinite(output))
        throw new ArithmeticException("The PID output exceeded the finite numeric range.");

      if(_autoTuningEnabled)
      {
        var autoTuneOutput = ProcessAutoTuneSample(measurement, deltaSeconds, setpoint);
        if(autoTuneOutput.HasValue)
          output = autoTuneOutput.Value;
      }

      output = Quantize(Clamp(output, MinOutput, MaxOutput), _outputResolution);
      _previousCalculatedValue = _latestCalculatedValue;
      _latestCalculatedValue = output;
      _latestSetpoint = setpoint;
      _latestMeasurement = measurement;
      _latestTimeDelta = timeDelta.Clone();
      state = CreateState(setpoint, measurement, error, output, deltaSeconds, true);
    }

  Publish:
    PublishState(state);
    return output;
  }

  public override Task EnterSafeMode(CancellationToken ct)
  {
    if(!_disposed)
    {
      ct.ThrowIfCancellationRequested();
      Reset();
    }

    return Task.CompletedTask;
  }

  public override Task<CommandResult> ExecuteCommand(string command, List<DeviceCommandArgument> arguments, CancellationToken token)
  {
    try
    {
      token.ThrowIfCancellationRequested();
      switch(command)
      {
        case "Reset":
          Reset();
          return Task.FromResult(new CommandResult { Success = true });
        case "EnableAutoTuning":
          EnableAutoTuning();
          return Task.FromResult(new CommandResult { Success = true });
        case "DisableAutoTuning":
          DisableAutoTuning();
          return Task.FromResult(new CommandResult { Success = true });
        case "ResetAutoTunedGains":
          ResetAutoTunedGains();
          return Task.FromResult(new CommandResult { Success = true });
        case "GetGains":
          return Task.FromResult(new CommandResult { Success = true, Result = AresValueHelper.CreateStruct(GetGains()) });
        case "Calculate":
          return Task.FromResult(ExecuteCalculateCommand(arguments));
        default:
          return Task.FromResult(new CommandResult { Success = false, Error = $"Invalid or unsupported command: '{command}'" });
      }
    }
    catch(Exception ex)
    {
      return Task.FromResult(new CommandResult { Success = false, Error = ex.Message });
    }
  }

  public override Task<AresStruct> GetSettings()
  {
    lock(_sync)
      return Task.FromResult(CreateSettingsStruct());
  }

  public override Task<AresStruct> GetState()
  {
    lock(_sync)
      return Task.FromResult(_stateSubject.Value.Clone());
  }

  public void Reset()
  {
    AresStruct state;
    lock(_sync)
    {
      ObjectDisposedException.ThrowIf(_disposed, this);
      ClearControllerState();
      ClearAutoTuneState();
      _autoTuneStatus = _autoTuningEnabled ? "Armed" : "Disabled";
      state = CreateCurrentState();
    }

    PublishState(state);
  }

  public override Task UpdateSettings(AresStruct settings)
  {
    ArgumentNullException.ThrowIfNull(settings);

    AresStruct state;
    lock(_sync)
    {
      ObjectDisposedException.ThrowIf(_disposed, this);
      if(!TryApplySettings(settings, out var error))
        throw new ArgumentException(error, nameof(settings));

      _settingsAreValid = true;
      ClearControllerState();
      ClearAutoTuneState();
      _autoTuneStatus = _autoTuningEnabled ? "Armed" : "Disabled";
      state = CreateCurrentState();
    }

    PublishState(state);
    return Task.CompletedTask;
  }

  protected override Task<List<DeviceCommandDescriptor>> BuildCommandDescriptorsAsync()
  {
    var gainsSchema = AresSchemaBuilder.Empty()
      .AddEntry("ConfiguredKp", AresSchemaBuilder.NumberEntry().Build())
      .AddEntry("ConfiguredKi", AresSchemaBuilder.NumberEntry().Build())
      .AddEntry("ConfiguredKd", AresSchemaBuilder.NumberEntry().Build())
      .AddEntry("ActiveKp", AresSchemaBuilder.NumberEntry().Build())
      .AddEntry("ActiveKi", AresSchemaBuilder.NumberEntry().Build())
      .AddEntry("ActiveKd", AresSchemaBuilder.NumberEntry().Build())
      .AddEntry("AutoTuningEnabled", AresSchemaBuilder.Entry(AresDataType.Boolean).Build())
      .AddEntry("AutoTuneMethod", AresSchemaBuilder.Entry(AresDataType.String).Build())
      .Build();

    return Task.FromResult(new List<DeviceCommandDescriptor>
    {
      new()
      {
        Name = "Reset",
        Description = "Clears the PID integral, derivative, and auto-tuning state."
      },
      new()
      {
        Name = "EnableAutoTuning",
        Description = "Enables optional passive step-response auto-tuning. User-provided gains are preserved."
      },
      new()
      {
        Name = "DisableAutoTuning",
        Description = "Disables auto-tuning and leaves the currently active gains unchanged."
      },
      new()
      {
        Name = "ResetAutoTunedGains",
        Description = "Restores the active gains to the user-provided configured gains."
      },
      new()
      {
        Name = "GetGains",
        Description = "Returns configured and currently active PID gains.",
        OutputSchema = AresSchemaBuilder.Entry(AresDataType.Struct).WithStructSchema(gainsSchema).Build()
      },
      new()
      {
        Name = "Calculate",
        Description = "Performs a PID calculation and, when enabled, passively analyzes the sample for step-response auto-tuning.",
        InputSchema = AresSchemaBuilder.Empty()
          .AddEntry(PIDControllerCommandParameter.Measurement.ToString(), AresSchemaBuilder.FloatEntry().Build())
          .AddEntry(PIDControllerCommandParameter.Setpoint.ToString(), AresSchemaBuilder.FloatEntry().Build())
          .AddEntry(PIDControllerCommandParameter.StartTime.ToString(), AresSchemaBuilder.TimestampEntry().Build())
          .AddEntry(PIDControllerCommandParameter.EndTime.ToString(), AresSchemaBuilder.TimestampEntry().Build())
          .Build(),
        OutputSchema = AresSchemaBuilder.FloatEntry().WithDescription("The calculated controller output.").Build()
      }
    });
  }

  public ValueTask DisposeAsync()
  {
    lock(_publicationGate)
    {
      lock(_sync)
      {
        if(_disposed)
          return ValueTask.CompletedTask;

        _disposed = true;
        _stateSubject.OnCompleted();
        _stateSubject.Dispose();
      }
    }

    return ValueTask.CompletedTask;
  }

  protected override void Dispose(bool disposing)
  {
    if(disposing)
      DisposeAsync().AsTask().GetAwaiter().GetResult();

    base.Dispose(disposing);
  }

  private CommandResult ExecuteCalculateCommand(List<DeviceCommandArgument> arguments)
  {
    var measurement = arguments.FirstOrDefault(d => d.ArgName == PIDControllerCommandParameter.Measurement.ToString());
    var setpoint = arguments.FirstOrDefault(d => d.ArgName == PIDControllerCommandParameter.Setpoint.ToString());
    var startTime = arguments.FirstOrDefault(d => d.ArgName == PIDControllerCommandParameter.StartTime.ToString());
    var endTime = arguments.FirstOrDefault(d => d.ArgName == PIDControllerCommandParameter.EndTime.ToString());

    if(measurement is null || setpoint is null || startTime is null || endTime is null)
      return new CommandResult { Success = false, Error = "Calculate requires Measurement, Setpoint, StartTime, and EndTime arguments." };

    if(!setpoint.ArgValue.TryGetNumericValue(out var setpointValue)
      || !measurement.ArgValue.TryGetNumericValue(out var measurementValue))
      return new CommandResult { Success = false, Error = "Calculate requires numeric Setpoint and Measurement arguments." };

    var delta = endTime.ArgValue.TimestampValue - startTime.ArgValue.TimestampValue;
    var response = Calculate(setpointValue, measurementValue, delta);
    return new CommandResult { Success = true, Result = AresValueHelper.CreateFloat(response) };
  }

  private AresStruct GetGains()
    => AresStructHelper.CreateNumberStruct("ConfiguredKp", _configuredKp)
      .AddNumber("ConfiguredKi", _configuredKi)
      .AddNumber("ConfiguredKd", _configuredKd)
      .AddString("AutoTuneMethod", _autoTuneMethod.ToString())
      .AddNumber("ActiveKp", Kp)
      .AddNumber("ActiveKi", Ki)
      .AddNumber("ActiveKd", Kd)
      .AddBool("AutoTuningEnabled", _autoTuningEnabled);

  private bool TryApplySettings(AresStruct settings, out string error)
  {
    if(!TryGetNumber(settings, KpSettingKey, out var kp)
      || !TryGetNumber(settings, KiSettingKey, out var ki)
      || !TryGetNumber(settings, KdSettingKey, out var kd)
      || !TryGetNumber(settings, MinOutputSettingKey, out var minOutput)
      || !TryGetNumber(settings, MaxOutputSettingKey, out var maxOutput))
    {
      error = "Kp, Ki, Kd, MinOutput, and MaxOutput must be finite numeric settings.";
      return false;
    }

    var derivativeFilter = DerivativeFilterCoefficient;
    if(settings.Fields.TryGetValue(DerivativeFilterCoefficientSettingKey, out var derivativeFilterValue)
      && !TryGetNumber(derivativeFilterValue, out derivativeFilter))
    {
      error = "DerivativeFilterCoefficient must be a finite number between zero and one.";
      return false;
    }

    var lambda = _autoTuneLambdaSeconds;
    if(settings.Fields.TryGetValue(AutoTuneLambdaSecondsSettingKey, out var lambdaValue)
      && !TryGetNumber(lambdaValue, out lambda))
    {
      error = "AutoTuneLambdaSeconds must be a finite positive number.";
      return false;
    }

    if(minOutput > maxOutput)
    {
      error = "MinOutput must not exceed MaxOutput.";
      return false;
    }

    if(derivativeFilter is < 0 or > 1)
    {
      error = "DerivativeFilterCoefficient must be between zero and one.";
      return false;
    }

    if(lambda <= 0)
    {
      error = "AutoTuneLambdaSeconds must be positive.";
      return false;
    }

    var baselineOutput = _autoTuneBaselineOutput;
    if(settings.Fields.TryGetValue(AutoTuneBaselineOutputSettingKey, out var baselineOutputValue)
      && !TryGetNumber(baselineOutputValue, out baselineOutput))
    {
      error = "AutoTuneBaselineOutput must be a finite number.";
      return false;
    }

    var outputStep = _autoTuneOutputStep;
    if(settings.Fields.TryGetValue(AutoTuneOutputStepSettingKey, out var outputStepValue)
      && !TryGetNumber(outputStepValue, out outputStep))
    {
      error = "AutoTuneOutputStep must be a finite nonzero number.";
      return false;
    }

    var maximumDurationSeconds = _autoTuneMaximumDurationSeconds;
    if(settings.Fields.TryGetValue(AutoTuneMaximumDurationSecondsSettingKey, out var maximumDurationValue)
      && !TryGetNumber(maximumDurationValue, out maximumDurationSeconds))
    {
      error = "AutoTuneMaximumDurationSeconds must be a finite positive number.";
      return false;
    }

    var minimumResponseDurationSeconds = _autoTuneMinimumResponseDurationSeconds;
    if(settings.Fields.TryGetValue(AutoTuneMinimumResponseDurationSecondsSettingKey, out var minimumResponseDurationValue)
      && !TryGetNumber(minimumResponseDurationValue, out minimumResponseDurationSeconds))
    {
      error = "AutoTuneMinimumResponseDurationSeconds must be a finite nonnegative number.";
      return false;
    }

    var settledSlopeTolerance = _autoTuneSettledSlopeTolerance;
    if(settings.Fields.TryGetValue(AutoTuneSettledSlopeToleranceSettingKey, out var settledSlopeToleranceValue)
      && !TryGetNumber(settledSlopeToleranceValue, out settledSlopeTolerance))
    {
      error = "AutoTuneSettledSlopeTolerance must be a finite positive measurement rate.";
      return false;
    }

    var requiredSettledSamples = _autoTuneRequiredSettledSamples;
    if(settings.Fields.TryGetValue(AutoTuneRequiredSettledSamplesSettingKey, out var requiredSettledSamplesValue))
    {
      if(!TryGetNumber(requiredSettledSamplesValue, out var requiredSettledSamplesNumber)
        || requiredSettledSamplesNumber < 1
        || requiredSettledSamplesNumber != Math.Truncate(requiredSettledSamplesNumber)
        || requiredSettledSamplesNumber > int.MaxValue)
      {
        error = "AutoTuneRequiredSettledSamples must be a positive integer.";
        return false;
      }
      requiredSettledSamples = (int)requiredSettledSamplesNumber;
    }

    var inputResolution = _inputResolution;
    if(settings.Fields.TryGetValue(InputResolutionSettingKey, out var inputResolutionValue)
      && !TryGetNumber(inputResolutionValue, out inputResolution))
    {
      error = "InputResolution must be a finite nonnegative number.";
      return false;
    }

    var outputResolution = _outputResolution;
    if(settings.Fields.TryGetValue(OutputResolutionSettingKey, out var outputResolutionValue)
      && !TryGetNumber(outputResolutionValue, out outputResolution))
    {
      error = "OutputResolution must be a finite nonnegative number.";
      return false;
    }

    if(outputStep == 0 || baselineOutput < minOutput || baselineOutput > maxOutput
      || maximumDurationSeconds <= 0 || minimumResponseDurationSeconds < 0
      || minimumResponseDurationSeconds >= maximumDurationSeconds || settledSlopeTolerance <= 0
      || inputResolution < 0 || outputResolution < 0)
    {
      error = "Auto-tune durations, step, and settling tolerance are invalid.";
      return false;
    }

    var applyGains = _autoTuneApplyGains;
    if(settings.Fields.TryGetValue(AutoTuneApplyGainsSettingKey, out var applyGainsValue))
    {
      if(!applyGainsValue.HasBoolValue)
      {
        error = "AutoTuneApplyGains must be a boolean.";
        return false;
      }
      applyGains = applyGainsValue.BoolValue;
    }

    var method = _autoTuneMethod;
    if(settings.Fields.TryGetValue(AutoTuneMethodSettingKey, out var methodValue)
      && (!methodValue.HasStringValue
        || !System.Enum.TryParse(methodValue.StringValue, true, out method)
        || !System.Enum.IsDefined(method)))
    {
      error = "AutoTuneMethod must be IMC, Lambda, or CohenCoon.";
      return false;
    }

    _configuredKp = kp;
    _configuredKi = ki;
    _configuredKd = kd;
    _stepResponseAutoTuner?.UpdateConfiguredGains(kp, ki, kd);
    Kp = kp;
    Ki = ki;
    Kd = kd;
    MinOutput = minOutput;
    MaxOutput = maxOutput;
    DerivativeFilterCoefficient = derivativeFilter;
    _autoTuneLambdaSeconds = lambda;
    _autoTuneBaselineOutput = baselineOutput;
    _autoTuneOutputStep = outputStep;
    _inputResolution = inputResolution;
    _outputResolution = outputResolution;
    _autoTuneMaximumDurationSeconds = maximumDurationSeconds;
    _autoTuneMinimumResponseDurationSeconds = minimumResponseDurationSeconds;
    _autoTuneSettledSlopeTolerance = settledSlopeTolerance;
    _autoTuneRequiredSettledSamples = requiredSettledSamples;
    _autoTuneApplyGains = applyGains;
    _autoTuneMethod = method;
    error = string.Empty;
    return true;
  }

  private AresStruct CreateSettingsStruct()
    => AresStructHelper.CreateNumberStruct(KpSettingKey, _configuredKp)
      .AddNumber(KiSettingKey, _configuredKi)
      .AddNumber(KdSettingKey, _configuredKd)
      .AddNumber(MinOutputSettingKey, MinOutput)
      .AddNumber(MaxOutputSettingKey, MaxOutput)
      .AddNumber(DerivativeFilterCoefficientSettingKey, DerivativeFilterCoefficient)
      .AddNumber(AutoTuneLambdaSecondsSettingKey, _autoTuneLambdaSeconds)
      .AddString(AutoTuneMethodSettingKey, _autoTuneMethod.ToString())
      .AddNumber(AutoTuneBaselineOutputSettingKey, _autoTuneBaselineOutput)
      .AddNumber(AutoTuneOutputStepSettingKey, _autoTuneOutputStep)
      .AddNumber(InputResolutionSettingKey, _inputResolution)
      .AddNumber(OutputResolutionSettingKey, _outputResolution)
      .AddNumber(AutoTuneMaximumDurationSecondsSettingKey, _autoTuneMaximumDurationSeconds)
      .AddNumber(AutoTuneMinimumResponseDurationSecondsSettingKey, _autoTuneMinimumResponseDurationSeconds)
      .AddNumber(AutoTuneSettledSlopeToleranceSettingKey, _autoTuneSettledSlopeTolerance)
      .AddNumber(AutoTuneRequiredSettledSamplesSettingKey, _autoTuneRequiredSettledSamples)
      .AddBool(AutoTuneApplyGainsSettingKey, _autoTuneApplyGains);

  private AresStruct CreateCurrentState()
    => CreateState(
      _latestSetpoint ?? 0,
      _latestMeasurement ?? 0,
      (_latestSetpoint ?? 0) - (_latestMeasurement ?? 0),
      _latestCalculatedValue ?? 0,
      _latestTimeDelta is null ? 0 : ToSeconds(_latestTimeDelta),
      _latestCalculatedValue is not null);

  private AresStruct CreateInitialState() => CreateCurrentState();

  private AresStruct CreateState(double setpoint, double measurement, double error, double output, double deltaSeconds, bool hasCalculation)
    => AresStructHelper.CreateNumberStruct("Setpoint", setpoint)
      .AddNumber("Measurement", measurement)
      .AddNumber("Error", error)
      .AddNumber("Output", output)
      .AddNumber("Integral", _integral)
      .AddNumber("Derivative", _filteredDerivative)
      .AddNumber("TimeDeltaSeconds", hasCalculation ? deltaSeconds : 0)
      .AddNumber("ConfiguredKp", _configuredKp)
      .AddNumber("ConfiguredKi", _configuredKi)
      .AddNumber("ConfiguredKd", _configuredKd)
      .AddNumber("ActiveKp", Kp)
      .AddNumber("ActiveKi", Ki)
      .AddNumber("ActiveKd", Kd)
      .AddBool("AutoTuningEnabled", _autoTuningEnabled)
      .AddString("AutoTuneMethod", _autoTuneMethod.ToString())
      .AddString("AutoTuneStatus", _autoTuneStatus)
      .AddString("AutoTunePhase", _stepResponseAutoTuner.Phase)
      .AddNumber("AutoTuneExcitationOutput", _stepResponseAutoTuner.ForcedOutput ?? 0)
      .AddNumber("AutoTuneSampleCount", _stepResponseAutoTuner.SampleCount)
      .AddNumber("AutoTuneEstimatedGain", _stepResponseAutoTuner.LastResult.EstimatedGain)
      .AddNumber("AutoTuneEstimatedTauSeconds", _stepResponseAutoTuner.LastResult.TauSeconds)
      .AddNumber("AutoTuneEstimatedThetaSeconds", _stepResponseAutoTuner.LastResult.ThetaSeconds)
      .AddNumber("AutoTuneRecommendedKp", _stepResponseAutoTuner.LastResult.RecommendedKp)
      .AddNumber("AutoTuneRecommendedKi", _stepResponseAutoTuner.LastResult.RecommendedKi)
      .AddNumber("AutoTuneRecommendedKd", _stepResponseAutoTuner.LastResult.RecommendedKd);

  private void ClearControllerState()
  {
    _latestCalculatedValue = null;
    _previousCalculatedValue = null;
    _latestTimeDelta = null;
    _latestSetpoint = null;
    _latestMeasurement = null;
    _integral = 0;
    _filteredDerivative = 0;
    _hasDerivative = false;
    _elapsedSeconds = 0;
  }

  private void ClearAutoTuneState()
  {
    _stepResponseAutoTuner.Reset();
  }

  private double? ProcessAutoTuneSample(double measurement, double deltaSeconds, double setpoint)
  {
    if(!_stepResponseAutoTuner.IsActive)
    {
      if(!_stepResponseAutoTuner.CanStart)
        return null;

      var startResult = _stepResponseAutoTuner.Start(
        Quantize(_autoTuneBaselineOutput, _outputResolution),
        Quantize(_autoTuneOutputStep, _outputResolution),
        MinOutput,
        MaxOutput);
      _autoTuneStatus = startResult?.Status ?? "EstablishingBaseline";
      return _stepResponseAutoTuner.ForcedOutput;
    }

    var options = new StepResponseAutoTuneOptions(
      _autoTuneMaximumDurationSeconds,
      _autoTuneMinimumResponseDurationSeconds,
      Math.Max(_autoTuneSettledSlopeTolerance, _inputResolution / Math.Max(deltaSeconds, 1e-9)),
      _autoTuneRequiredSettledSamples);
    var heldOutput = _stepResponseAutoTuner.ForcedOutput ?? _autoTuneBaselineOutput;
    var result = _stepResponseAutoTuner.Observe(measurement, deltaSeconds, options, _autoTuneLambdaSeconds, _autoTuneMethod);
    _autoTuneStatus = _stepResponseAutoTuner.IsActive ? _stepResponseAutoTuner.Phase : result?.Status ?? _autoTuneStatus;
    if(result is null)
      return _stepResponseAutoTuner.ForcedOutput;

    if(result.IsValid && _autoTuneApplyGains)
    {
      (Kp, Ki, Kd) = (result.RecommendedKp, result.RecommendedKi, result.RecommendedKd);
      InitializeBumplessTransfer(setpoint, measurement, heldOutput);
      return Quantize(heldOutput, _outputResolution);
    }

    ClearControllerState();
    return Quantize(_autoTuneBaselineOutput, _outputResolution);
  }

  private void InitializeBumplessTransfer(double setpoint, double measurement, double heldOutput)
  {
    _integral = 0;
    _filteredDerivative = 0;
    _hasDerivative = false;
    _latestMeasurement = measurement;
    _latestSetpoint = setpoint;
    _latestCalculatedValue = heldOutput;
    _previousCalculatedValue = heldOutput;

    if(Ki != 0)
      _integral = Clamp((heldOutput - Kp * (setpoint - measurement)) / Ki,
        -MaximumIntegralMagnitude, MaximumIntegralMagnitude);
  }

  private static bool TryGetNumber(AresStruct settings, string key, out double value)
  {
    value = default;
    return settings.Fields.TryGetValue(key, out var setting) && TryGetNumber(setting, out value);
  }

  private static bool TryGetNumber(AresValue setting, out double value)
  {
    value = default;
    if(setting.HasNumberValue)
      value = setting.NumberValue;
    else if(setting.HasFloatValue)
      value = setting.FloatValue;
    else
      return false;

    return double.IsFinite(value);
  }

  private static double ToSeconds(Duration duration)
    => duration.Seconds + duration.Nanos / 1_000_000_000d;

  private static double Clamp(double value, double minimum, double maximum)
    => Math.Min(Math.Max(value, minimum), maximum);

  private static double Quantize(double value, double resolution)
    => resolution <= 0 ? value : Math.Round(value / resolution, MidpointRounding.AwayFromZero) * resolution;

  private void PublishState(AresStruct state)
  {
    lock(_publicationGate)
    {
      lock(_sync)
        ObjectDisposedException.ThrowIf(_disposed, this);
      _stateSubject.OnNext(state);
    }
  }

}
