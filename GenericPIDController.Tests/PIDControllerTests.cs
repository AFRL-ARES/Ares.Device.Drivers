using Ares.Datamodel;
using Ares.Datamodel.Device;
using Ares.Datamodel.Extensions;
using GenericPIDController;
using GenericPIDController.AutoTuning;
using Google.Protobuf.WellKnownTypes;
using Microsoft.Extensions.Logging.Abstractions;
using Microsoft.VisualStudio.TestTools.UnitTesting;

namespace GenericPIDController.Tests;

[TestClass]
public sealed class PIDControllerTests
{
  [TestMethod]
  public void ProportionalOnlyControllerReturnsExpectedOutput()
  {
    using var controller = CreateController(kp: 2, ki: 0, kd: 0, minOutput: -100, maxOutput: 100);

    var output = controller.Calculate(10, 7, Seconds(1));

    Assert.AreEqual(6, output, 1e-12);
  }

  [TestMethod]
  public void IntegralTermAccumulatesAcrossCalculations()
  {
    using var controller = CreateController(kp: 0, ki: 2, kd: 0, minOutput: -100, maxOutput: 100);

    Assert.AreEqual(2, controller.Calculate(1, 0, Seconds(1)), 1e-12);
    Assert.AreEqual(4, controller.Calculate(1, 0, Seconds(1)), 1e-12);
  }

  [TestMethod]
  public void DerivativeTermRespondsToMeasurementChange()
  {
    using var controller = CreateController(kp: 0, ki: 0, kd: 2, minOutput: -100, maxOutput: 100);

    controller.Calculate(0, 0, Seconds(1));
    var output = controller.Calculate(0, 3, Seconds(1));

    // Derivative is based on measurement change, so a rising measurement produces
    // a negative derivative contribution when the target is unchanged.
    Assert.AreEqual(-6, output, 1e-12);
  }

  [TestMethod]
  public void OutputIsClampedToConfiguredLimits()
  {
    using var controller = CreateController(kp: 10, ki: 0, kd: 0, minOutput: 0, maxOutput: 100);

    Assert.AreEqual(100, controller.Calculate(20, 0, Seconds(1)), 1e-12);
    Assert.AreEqual(0, controller.Calculate(0, 20, Seconds(1)), 1e-12);
  }

  [TestMethod]
  public void OutputQuantizationDoesNotExceedConfiguredLimits()
  {
    using var controller = CreateController(
      kp: 1,
      ki: 0,
      kd: 0,
      minOutput: 0,
      maxOutput: 1,
      outputResolution: 0.6);

    Assert.AreEqual(1, controller.Calculate(1, 0, Seconds(1)), 1e-12);
  }

  [TestMethod]
  public void IntegralDoesNotWindUpAgainstOutputLimit()
  {
    using var controller = CreateController(kp: 0, ki: 1, kd: 0, minOutput: 0, maxOutput: 10);

    Assert.AreEqual(10, controller.Calculate(20, 0, Seconds(1)), 1e-12);
    Assert.AreEqual(10, controller.Calculate(20, 0, Seconds(1)), 1e-12);

    // Once the error reverses, the integral is allowed to unwind and the output
    // leaves saturation instead of remaining stuck at the upper limit.
    Assert.AreEqual(0, controller.Calculate(0, 20, Seconds(1)), 1e-12);
  }

  [TestMethod]
  public void ResetClearsIntegralAndDerivativeHistory()
  {
    using var controller = CreateController(kp: 0, ki: 1, kd: 1, minOutput: -100, maxOutput: 100);

    controller.Calculate(10, 0, Seconds(1));
    controller.Calculate(10, 5, Seconds(1));
    controller.Reset();

    var output = controller.Calculate(0, 0, Seconds(1));

    Assert.AreEqual(0, output, 1e-12);
  }

  [TestMethod]
  public void DerivativeFilterBlendsNewAndPreviousDerivative()
  {
    using var controller = CreateController(
      kp: 0,
      ki: 0,
      kd: 1,
      minOutput: -100,
      maxOutput: 100,
      derivativeFilterCoefficient: 0.5);

    controller.Calculate(0, 0, Seconds(1));
    Assert.AreEqual(-5, controller.Calculate(0, 10, Seconds(1)), 1e-12);
    Assert.AreEqual(-2.5, controller.Calculate(0, 10, Seconds(1)), 1e-12);
  }

  [TestMethod]
  public void InvalidDurationIsRejected()
  {
    using var controller = CreateController(kp: 1, ki: 0, kd: 0, minOutput: 0, maxOutput: 100);

    Assert.ThrowsException<ArgumentOutOfRangeException>(
      () => controller.Calculate(1, 0, Seconds(0)));
  }

  [TestMethod]
  public void InvalidSettingsAreRejectedDuringActivation()
  {
    using var controller = CreateController(
      kp: 1,
      ki: 0,
      kd: 0,
      minOutput: 100,
      maxOutput: 0);

    var activated = controller.Activate(CancellationToken.None).GetAwaiter().GetResult();

    Assert.IsFalse(activated);
  }

  [TestMethod]
  public async Task InvalidAutoTuneMethodLeavesSettingsAndControllerHistoryUnchanged()
  {
    using var controller = CreateController(kp: 1, ki: 1, kd: 0, minOutput: 0, maxOutput: 100);
    var originalSettings = await controller.GetSettings();
    var update = originalSettings.Clone();
    update.Fields[PIDController.KpSettingKey] = AresValueHelper.CreateNumber(2);
    update.Fields[PIDController.MaxOutputSettingKey] = AresValueHelper.CreateNumber(2);
    update.Fields[PIDController.AutoTuneMethodSettingKey] = AresValueHelper.CreateString("999");

    Assert.AreEqual(2, controller.Calculate(1, 0, Seconds(1)), 1e-12);
    await Assert.ThrowsExceptionAsync<ArgumentException>(() => controller.UpdateSettings(update));

    Assert.AreEqual(originalSettings, await controller.GetSettings());
    Assert.AreEqual(3, controller.Calculate(1, 0, Seconds(1)), 1e-12);
  }

  [TestMethod]
  public void EnableAutoTuningPreservesConfiguredGains()
  {
    using var controller = CreateController(kp: 2, ki: 0.5, kd: 0.1, minOutput: -100, maxOutput: 100);

    controller.StartAutoTuning(new AutoTuneRequest(0, 10, 3, 900, 60, 0.02, 5, false));
    var gains = controller.ExecuteCommand("GetGains", new(), CancellationToken.None).GetAwaiter().GetResult();
    var state = gains.Result!.StructValue;

    Assert.IsTrue(state.Fields["AutoTuningEnabled"].BoolValue);
    Assert.AreEqual(2, state.Fields["ConfiguredKp"].NumberValue, 1e-12);
    Assert.AreEqual(2, state.Fields["ActiveKp"].NumberValue, 1e-12);
  }

  [TestMethod]
  public void DisableAutoTuningLeavesActiveGainsUnchanged()
  {
    using var controller = CreateController(kp: 2, ki: 0.5, kd: 0.1, minOutput: -100, maxOutput: 100);

    controller.StartAutoTuning(new AutoTuneRequest(0, 10, 3, 900, 60, 0.02, 5, false));
    controller.Calculate(1, 0, Seconds(1));
    controller.DisableAutoTuning();

    var gains = controller.ExecuteCommand("GetGains", new(), CancellationToken.None).GetAwaiter().GetResult().Result!.StructValue;
    Assert.IsFalse(gains.Fields["AutoTuningEnabled"].BoolValue);
    Assert.AreEqual(2, gains.Fields["ActiveKp"].NumberValue, 1e-12);
  }

  [TestMethod]
  public void ResetAutoTunedGainsRestoresConfiguredGains()
  {
    using var controller = CreateController(kp: 2, ki: 0.5, kd: 0.1, minOutput: -100, maxOutput: 100);

    controller.StartAutoTuning(new AutoTuneRequest(0, 10, 3, 900, 60, 0.02, 5, false));
    controller.ResetAutoTunedGains();
    var gains = controller.ExecuteCommand("GetGains", new(), CancellationToken.None).GetAwaiter().GetResult().Result!.StructValue;

    Assert.IsTrue(gains.Fields["AutoTuningEnabled"].BoolValue);
    Assert.AreEqual(2, gains.Fields["ActiveKp"].NumberValue, 1e-12);
    Assert.AreEqual(0.5, gains.Fields["ActiveKi"].NumberValue, 1e-12);
    Assert.AreEqual(0.1, gains.Fields["ActiveKd"].NumberValue, 1e-12);
  }

  [TestMethod]
  public void AutoTuningUpdatesActiveGainsAfterAStableOutputResponse()
  {
    using var controller = CreateController(kp: 1, ki: 0.1, kd: 0, minOutput: 0, maxOutput: 100, lambda: 1);
    controller.StartAutoTuning(new AutoTuneRequest(0, 10, 3, 900, 60, 0.02, 5, false));
    controller.StartAutoTuning(new AutoTuneRequest(0, 10, 1, 300, 60, 0.02, 5, true));

    for(var i = 0; i < 65; i++)
      controller.Calculate(0, 0, Seconds(1));

    controller.Calculate(10, 2, Seconds(1));
    controller.Calculate(10, 4, Seconds(1));
    for(var i = 0; i < 65; i++)
      controller.Calculate(10, 5, Seconds(1));

    var gains = controller.ExecuteCommand("GetGains", new(), CancellationToken.None).GetAwaiter().GetResult().Result!.StructValue;
    Assert.AreNotEqual(1, gains.Fields["ActiveKp"].NumberValue, 1e-12);
    Assert.AreEqual(1, gains.Fields["ConfiguredKp"].NumberValue, 1e-12);
  }

  [DataTestMethod]
  [DataRow(10, -1)]
  [DataRow(-10, 1)]
  public async Task AutoTuningAppliesNegativeGainsForReverseActingProcess(int outputStep, int responseDirection)
  {
    using var controller = CreateController(kp: 1, ki: 0.1, kd: 0, minOutput: 0, maxOutput: 100);
    controller.StartAutoTuning(new AutoTuneRequest(50, outputStep, 1, 30, 6, 0.02, 3, true));

    for(var i = 0; i < 6; i++)
      controller.Calculate(20, 20, Seconds(1));
    Assert.AreEqual(50 + outputStep, controller.Calculate(20, 20, Seconds(1)), 1e-12);

    controller.Calculate(20, 20 + 2 * responseDirection, Seconds(1));
    controller.Calculate(20, 20 + 4 * responseDirection, Seconds(1));
    for(var i = 0; i < 4; i++)
      controller.Calculate(20, 20 + 5 * responseDirection, Seconds(1));

    var state = await controller.GetState();
    Assert.AreEqual("Tuned", state.Fields["AutoTuneStatus"].StringValue);
    Assert.AreEqual(-0.5, state.Fields["AutoTuneEstimatedGain"].NumberValue, 1e-12);
    Assert.IsTrue(state.Fields["ActiveKp"].NumberValue < 0);
    Assert.IsTrue(state.Fields["ActiveKi"].NumberValue < 0);
  }

  [TestMethod]
  public async Task AutoTuningEstimatesGainFromActualOutputStep()
  {
    using var controller = CreateController(kp: 1, ki: 0.1, kd: 0, minOutput: 0, maxOutput: 1, outputResolution: 0.6);
    controller.StartAutoTuning(new AutoTuneRequest(1, -0.6, 1, 30, 6, 0.02, 3, true));

    for(var i = 0; i < 6; i++)
      Assert.AreEqual(1, controller.Calculate(10, 10, Seconds(1)), 1e-12);
    Assert.AreEqual(0.6, controller.Calculate(10, 10, Seconds(1)), 1e-12);

    controller.Calculate(8, 9, Seconds(1));
    controller.Calculate(8, 8.5, Seconds(1));
    for(var i = 0; i < 4; i++)
      Assert.AreEqual(0.6, controller.Calculate(8, 8, Seconds(1)), 1e-12);

    var state = await controller.GetState();
    Assert.AreEqual("Tuned", state.Fields["AutoTuneStatus"].StringValue);
    Assert.AreEqual(5, state.Fields["AutoTuneEstimatedGain"].NumberValue, 1e-12);
    Assert.AreEqual(0.6, controller.Calculate(8, 8, Seconds(1)), 1e-12);
  }

  [TestMethod]
  public async Task AutoTuningRejectsTargetsThatResolveToTheSameOutput()
  {
    using var controller = CreateController(kp: 1, ki: 0, kd: 0, minOutput: 0.2, maxOutput: 0.4, outputResolution: 0.5);
    controller.StartAutoTuning(new AutoTuneRequest(0.2, -0.5, 1, 30, 6, 0.02, 3, false));

    controller.Calculate(0, 0, Seconds(1));

    var state = await controller.GetState();
    Assert.AreEqual("OutputStepClamped", state.Fields["AutoTuneStatus"].StringValue);
    Assert.AreEqual("Idle", state.Fields["AutoTunePhase"].StringValue);
  }

  [DataTestMethod]
  [DataRow("OutputStep", "-10")]
  [DataRow("ApplyGains", "true")]
  public async Task StartAutoTuningCommandRejectsWrongArgumentTypes(string name, string value)
  {
    using var controller = CreateController(kp: 1, ki: 0, kd: 0, minOutput: 0, maxOutput: 100);
    var before = await controller.GetState();

    var result = await controller.ExecuteCommand("StartAutoTuning",
      [new() { ArgName = name, ArgValue = AresValueHelper.CreateString(value) }], CancellationToken.None);

    Assert.IsFalse(result.Success);
    Assert.AreEqual(CommandStatusCode.InvalidCommand, result.StatusCode);
    StringAssert.Contains(result.Error, name);
    Assert.AreEqual(before, await controller.GetState());
    Assert.IsFalse(controller.AutoTuningEnabled);
  }

  [TestMethod]
  public async Task StartAutoTuningCommandRejectsFractionalSampleCount()
  {
    using var controller = CreateController(kp: 1, ki: 0, kd: 0, minOutput: 0, maxOutput: 100);

    var result = await controller.ExecuteCommand("StartAutoTuning",
      [new() { ArgName = "RequiredSettledSamples", ArgValue = AresValueHelper.CreateNumber(2.5) }], CancellationToken.None);

    Assert.IsFalse(result.Success);
    Assert.AreEqual(CommandStatusCode.InvalidCommand, result.StatusCode);
    StringAssert.Contains(result.Error, "RequiredSettledSamples");
    Assert.IsFalse(controller.AutoTuningEnabled);
  }

  [TestMethod]
  public async Task StartAutoTuningCommandReturnsOutOfRangeWithoutArming()
  {
    using var controller = CreateController(kp: 1, ki: 0, kd: 0, minOutput: 0, maxOutput: 100);
    var before = await controller.GetState();

    var result = await controller.ExecuteCommand("StartAutoTuning",
      [new() { ArgName = "BaselineOutput", ArgValue = AresValueHelper.CreateNumber(101) }], CancellationToken.None);

    Assert.IsFalse(result.Success);
    Assert.AreEqual(CommandStatusCode.OutOfRange, result.StatusCode);
    StringAssert.Contains(result.Error, "BaselineOutput");
    Assert.AreEqual(before, await controller.GetState());
  }

  [TestMethod]
  public async Task StartAutoTuningCommandWarnsAboutOmittedArguments()
  {
    using var controller = CreateController(kp: 1, ki: 0, kd: 0, minOutput: 0, maxOutput: 100);

    var result = await controller.ExecuteCommand("StartAutoTuning",
      [new() { ArgName = "BaselineOutput", ArgValue = AresValueHelper.CreateNumber(20) }], CancellationToken.None);

    Assert.IsTrue(result.Success, result.Error);
    Assert.IsNotNull(result.Result);
    Assert.AreEqual(CommandStatusCode.SuccessWithWarnings, result.StatusCode);
    StringAssert.StartsWith(result.Result.StringValue, "Warning:");
    StringAssert.Contains(result.Result.StringValue, "OutputStep=10");
    Assert.IsFalse(result.Result.StringValue.Contains("BaselineOutput"));
    Assert.AreEqual(20, controller.Calculate(0, 0, Seconds(1)), 1e-12);
  }

  [TestMethod]
  public void CalculateCommandUsesTimestampInterval()
  {
    using var controller = CreateController(kp: 2, ki: 0, kd: 0, minOutput: -100, maxOutput: 100);
    var start = Timestamp.FromDateTime(DateTime.UtcNow);
    var arguments = new List<DeviceCommandArgument>
    {
      new() { ArgName = PIDControllerCommandParameter.Setpoint.ToString(), ArgValue = AresValueHelper.CreateNumber(10) },
      new() { ArgName = PIDControllerCommandParameter.Measurement.ToString(), ArgValue = AresValueHelper.CreateNumber(7) },
      new() { ArgName = PIDControllerCommandParameter.StartTime.ToString(), ArgValue = AresValueHelper.CreateTimestamp(start) },
      new() { ArgName = PIDControllerCommandParameter.EndTime.ToString(), ArgValue = AresValueHelper.CreateTimestamp(start + Duration(1)) }
    };

    var result = controller.ExecuteCommand("Calculate", arguments, CancellationToken.None).GetAwaiter().GetResult();

    Assert.IsTrue(result.Success, result.Error);
    Assert.IsNotNull(result.Result);
    Assert.AreEqual(6, result.Result.FloatValue, 1e-5);
  }

  private static PIDController CreateController(
    double kp,
    double ki,
    double kd,
    double minOutput,
    double maxOutput,
    double derivativeFilterCoefficient = 1,
    double lambda = 3,
    double outputResolution = 0)
  {
    var settings = AresStructHelper.CreateNumberStruct(PIDController._kpSettingKey, kp)
      .AddNumber(PIDController._kiSettingKey, ki)
      .AddNumber(PIDController._kdSettingKey, kd)
      .AddNumber(PIDController._minOutputSettingKey, minOutput)
      .AddNumber(PIDController._maxOutputSettingKey, maxOutput)
      .AddNumber(PIDController._derivativeFilterCoefficientSettingKey, derivativeFilterCoefficient)
      .AddNumber(PIDController._autoTuneLambdaSecondsSettingKey, lambda)
      .AddNumber(PIDController.OutputResolutionSettingKey, outputResolution);

    var connectionInfo = new DeviceConnectionInfo
    {
      DeviceName = "PID Test Controller",
      DeviceId = "pid-test",
      DeviceSettings = settings
    };

    return new PIDController(connectionInfo, NullLogger.Instance);
  }

  private static Duration Seconds(long seconds)
    => new() { Seconds = seconds };

  private static Duration Duration(long seconds)
    => new() { Seconds = seconds };
}
