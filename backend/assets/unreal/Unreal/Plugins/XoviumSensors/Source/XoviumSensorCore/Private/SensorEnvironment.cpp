#include "SensorEnvironment.h"

bool FSensorAtmosphere::Validate(FString& Error) const
{
    Error.Reset();
    if (!FMath::IsFinite(SeaLevelPressurePa) || SeaLevelPressurePa <= 0
        || !FMath::IsFinite(SeaLevelTemperatureK) || SeaLevelTemperatureK <= 0
        || SeaLevelPressurePa > 1.e7 || SeaLevelTemperatureK > 10000)
        Error = TEXT("Sea-level atmosphere requires pressure in (0, 10000000] Pa and temperature in (0, 10000] K.");
    return Error.IsEmpty();
}
bool FSensorEnvironmentOverride::Validate(FString& Error) const
{
    if (!Atmosphere.Validate(Error)) return false;
    if (WindNedMps.ContainsNaN() || MagneticFieldNedTesla.ContainsNaN())
        Error = TEXT("Environment wind and magnetic field must be finite NED vectors (m/s and tesla).");
    return Error.IsEmpty();
}

bool FSensorVectorField::Validate(FString& Error) const
{
    Error.Reset();
    if (UniformValue.ContainsNaN() || OriginNedM.ContainsNaN() || SpacingM.ContainsNaN()) Error=TEXT("Vector field inputs must be finite.");
    else if (!bUniform)
    {
        const bool ValidDimensions=Dimensions.X>=2&&Dimensions.Y>=2&&Dimensions.Z>=2&&Dimensions.X<=256&&Dimensions.Y<=256&&Dimensions.Z<=256;
        const int64 Count=ValidDimensions?int64(Dimensions.X)*Dimensions.Y*Dimensions.Z:0;
        if (Dimensions.X<2 || Dimensions.Y<2 || Dimensions.Z<2 || Dimensions.X>256 || Dimensions.Y>256 || Dimensions.Z>256
            || SpacingM.GetMin()<=0 || TimesSeconds.IsEmpty() || Count*TimesSeconds.Num()>2000000 || Count*TimesSeconds.Num()!=Values.Num())
            Error=TEXT("Grid requires dimensions 2–256, positive spacing, times and matching values; at most 2,000,000 vectors.");
        else
        {
            for (int32 I=0;I<TimesSeconds.Num();++I)
                if (!FMath::IsFinite(TimesSeconds[I]) || TimesSeconds[I]<0 || (I>0 && TimesSeconds[I]<=TimesSeconds[I-1])) { Error=TEXT("Field times must be finite, nonnegative and strictly increasing."); break; }
            for (const auto& V:Values) if (V.ContainsNaN()) { Error=TEXT("Field values must be finite."); break; }
        }
    }
    return Error.IsEmpty();
}
FVector FSensorVectorField::Sample(const FVector& P, double T) const
{
    if (bUniform) return UniformValue;
    if (T<TimesSeconds[0] || T>TimesSeconds.Last()) return FVector::ZeroVector;
    const auto U=(P-OriginNedM)/SpacingM;
    FIntVector Lo;FVector W;
    for (int32 I=0;I<3;++I)
    {
        if (U[I]<0 || U[I]>Dimensions[I]-1) return FVector::ZeroVector;
        Lo[I]=FMath::Min(FMath::FloorToInt(U[I]),Dimensions[I]-2);W[I]=U[I]-Lo[I];
    }
    int32 T0=0,T1=TimesSeconds.Num()-1;
    while (T1-T0>1) { const int32 Mid=(T0+T1)/2; if (TimesSeconds[Mid]<=T) T0=Mid; else T1=Mid; }
    auto At=[&](int32 Time)
    {
        FVector Sum=FVector::ZeroVector;
        for (int32 Z=0;Z<2;++Z) for (int32 Y=0;Y<2;++Y) for (int32 X=0;X<2;++X)
            Sum+=Values[((Time*Dimensions.Z+Lo.Z+Z)*Dimensions.Y+Lo.Y+Y)*Dimensions.X+Lo.X+X]
                *(X?W.X:1-W.X)*(Y?W.Y:1-W.Y)*(Z?W.Z:1-W.Z);
        return Sum;
    };
    return T0==T1?At(T0):FMath::Lerp(At(T0),At(T1),(T-TimesSeconds[T0])/(TimesSeconds[T1]-TimesSeconds[T0]));
}
