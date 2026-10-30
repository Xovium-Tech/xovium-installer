/*
 * Scalar noise semantics adapted from gz-sensors 10.1.1 GaussianNoiseModel.cc.
 * Copyright (C) 2018 Open Source Robotics Foundation.
 * Licensed under the Apache License, Version 2.0.
 * https://www.apache.org/licenses/LICENSE-2.0
 * Distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND.
 * See ThirdParty/Gazebo-Apache-2.0.txt for the license and ThirdParty/NOTICE.
 * Xovium changes: native UE types, per-channel seeded streams, validated runtime
 * configuration, and preservation of random/bias state on configuration changes.
 */
#include "SensorNoise.h"
#include <cmath>

bool FSensorNoiseConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if (static_cast<uint8>(Type) > static_cast<uint8>(ESensorNoiseType::GaussianQuantized))
        Error = TEXT("Unknown noise model.");
    else if (!FMath::IsFinite(Mean) || !FMath::IsFinite(BiasMean) || !FMath::IsFinite(StdDev)
        || !FMath::IsFinite(BiasStdDev) || !FMath::IsFinite(DynamicBiasStdDev)
        || !FMath::IsFinite(DynamicBiasCorrelationTime) || !FMath::IsFinite(Precision)
        || StdDev < 0 || BiasStdDev < 0 || DynamicBiasStdDev < 0 || DynamicBiasCorrelationTime < 0 || Precision < 0)
        Error = TEXT("Noise values must be finite; deviations, correlation time and precision must be nonnegative.");
    return Error.IsEmpty();
}
double FSensorNoiseModel::Gaussian()
{
    const double U = FMath::Max(static_cast<double>(Random.GetFraction()), 1.e-12);
    return FMath::Sqrt(-2 * FMath::Loge(U)) * FMath::Cos(2 * UE_DOUBLE_PI * Random.GetFraction());
}
void FSensorNoiseModel::Reset(const FSensorNoiseConfiguration& Config, int32 Seed)
{
    FString Error;
    checkf(Config.Validate(Error), TEXT("%s"), *Error);
    Configuration = Config; Random.Initialize(Seed);
    Bias = Config.BiasMean + (Config.BiasStdDev > 0 ? Config.BiasStdDev * Gaussian() : 0);
    if (Random.GetFraction() < .5) Bias = -Bias;
}
bool FSensorNoiseModel::Configure(const FSensorNoiseConfiguration& Config, FString& Error)
{
    if (!Config.Validate(Error)) return false;
    Configuration = Config;
    return true;
}
double FSensorNoiseModel::Apply(double Input, double Dt)
{
    const auto& C = Configuration;
    if (C.Type == ESensorNoiseType::None) return Input;
    // Gazebo draws white noise before advancing the same bias initialized above.
    const double White = C.Mean + (C.StdDev > 0 ? C.StdDev * Gaussian() : 0);
    if (C.DynamicBiasStdDev > 0 && C.DynamicBiasCorrelationTime > 0 && Dt > 0 && FMath::IsFinite(Dt))
    {
        const double Tau = C.DynamicBiasCorrelationTime;
        const double Sigma = C.DynamicBiasStdDev * std::sqrt(-Tau * .5 * std::expm1(-2 * Dt / Tau));
        Bias = std::exp(-Dt / Tau) * Bias + Sigma * Gaussian();
    }
    double Output = Input + Bias + White;
    // Pinned Gazebo enables quantization for either Gaussian type, at > 1e-6.
    if (C.Precision > 1.e-6) Output = std::round(Output / C.Precision) * C.Precision;
    return Output;
}
