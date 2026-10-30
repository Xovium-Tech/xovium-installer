// Acoustic-beam/grid geometry adapted from gz-sensors DopplerVelocityLog.cc,
// Copyright 2022 Open Source Robotics Foundation, Apache-2.0. See ThirdParty/NOTICE.
#include "DvlTypes.h"
#include "SensorTypes.h"
#include "SensorJson.h"
#include "JsonObjectConverter.h"

bool FDvlConfiguration::LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error)
{
    auto Next=*this;TSharedPtr<FJsonObject> Canonical;
    if(!XoviumSensors::CanonicalSensorStructJson(Json,StaticStruct(),Canonical)
        ||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Next,0,0))
    {Error=TEXT("Unknown or invalid DVL property, enum, beam or dataset option.");return false;}
    if(!Next.Validate(0,Error))return false;*this=MoveTemp(Next);return true;
}

FDvlConfiguration::FDvlConfiguration()
{
    for (int32 I=0;I<4;++I) { FDvlBeamConfiguration B; B.Id=I+1; B.RotationRad=(45+90*I)*UE_DOUBLE_PI/180; Beams.Add(B); }
}
FVector XoviumSensors::DvlBeamAxisFrd(const FDvlBeamConfiguration& B)
{
    const auto Acoustic=RpyRotation(FVector(B.RotationRad,0,0))*RpyRotation(FVector(0,B.TiltRad,0));
    return FluToFrd(RpyRotation(FVector(0,UE_DOUBLE_PI/2,0)).RotateVector(Acoustic.RotateVector(FVector::XAxisVector)));
}
bool XoviumSensors::BuildDvlScan(const FDvlConfiguration& C,TArray<FDvlRay>& Rays,FString& Error)
{
    Rays.Reset();
    FVector2D Extent=FVector2D::ZeroVector;TArray<FVector2D> Centers;TArray<FVector> Axes;
    for (const auto& B:C.Beams)
    {
        const auto Q=RpyRotation(FVector(B.RotationRad,0,0))*RpyRotation(FVector(0,B.TiltRad,0));const auto A=Q.RotateVector(FVector::XAxisVector);Axes.Add(A);
        const FVector2D Center(FMath::Atan2(A.Y,A.X),FMath::Atan2(A.Z,FMath::Sqrt(A.X*A.X+A.Y*A.Y)));Centers.Add(Center);
        Extent.X=FMath::Max(Extent.X,FMath::Abs(Center.X)+B.ApertureRad/2);Extent.Y=FMath::Max(Extent.Y,FMath::Abs(Center.Y)+B.ApertureRad/2);
    }
    const double Width=2*Extent.X,Height=2*Extent.Y;
    if (!FMath::IsFinite(C.Resolution)||C.Resolution<=0||Width/C.Resolution>100000||Height/C.Resolution>100000) { Error=TEXT("DVL scan resolution is invalid or too fine."); return false; }
    int32 Nx=FMath::CeilToInt(Width/C.Resolution),Ny=FMath::CeilToInt(Height/C.Resolution); if (Nx%2==0) ++Nx; if (Ny%2==0) ++Ny;
    if (Nx<3||Ny<3) { Error=TEXT("DVL resolution is too coarse to sample beam cones."); return false; }
    const FVector2D Step(Width/(Nx-1),Height/(Ny-1));const auto ToSensor=RpyRotation(FVector(0,UE_DOUBLE_PI/2,0));int32 Candidates=0;
    for (int32 I=0;I<C.Beams.Num();++I)
    {
        const auto& B=C.Beams[I];const int32 Before=Rays.Num();
        const int32 X0=FMath::Clamp(int32((Centers[I].X-B.ApertureRad/2+Extent.X)/Step.X),0,Nx-1),X1=FMath::Clamp(int32((Centers[I].X+B.ApertureRad/2+Extent.X)/Step.X),0,Nx-1);
        const int32 Y0=FMath::Clamp(int32((Centers[I].Y-B.ApertureRad/2+Extent.Y)/Step.Y),0,Ny-1),Y1=FMath::Clamp(int32((Centers[I].Y+B.ApertureRad/2+Extent.Y)/Step.Y),0,Ny-1);
        if (int64(X1-X0)*(Y1-Y0)+Candidates>65536) { Error=TEXT("DVL scan exceeds 65,536 candidate rays."); return false; }
        Candidates+=(X1-X0)*(Y1-Y0);
        for (int32 Y=Y0;Y<Y1;++Y) for (int32 X=X0;X<X1;++X)
        {
            const double Az=X*Step.X-Extent.X,El=Y*Step.Y-Extent.Y;
            const FVector Dir(FMath::Cos(El)*FMath::Cos(Az),FMath::Cos(El)*FMath::Sin(Az),FMath::Sin(El));
            if (FVector::DotProduct(Dir,Axes[I])>FMath::Cos(B.ApertureRad/2)) Rays.Add({I,FluToFrd(ToSensor.RotateVector(Dir))});
        }
        if (Rays.Num()==Before) { Error=TEXT("A DVL beam contains no scan rays; decrease resolution step."); return false; }
    }
    return true;
}
bool FDvlConfiguration::Validate(double Rate,FString& Error) const
{
    Error.Reset();
    if (uint8(DeviceType)>uint8(EDvlDeviceType::PhasedArray)||uint8(BottomMode)>uint8(EDvlTrackingSwitch::Best)||uint8(WaterMode)>uint8(EDvlTrackingSwitch::Best)||uint8(WaterSource)>uint8(EDvlWaterSource::EnvironmentalDataset)) Error=TEXT("Unknown DVL device/tracking/water-source mode.");
    else if (Beams.Num()<3||Beams.Num()>32) Error=TEXT("DVL requires 3–32 beams.");
    else if (!FMath::IsFinite(MinimumRangeM)||!FMath::IsFinite(MaximumRangeM)||MinimumRangeM<=0||MaximumRangeM<=MinimumRangeM||MaximumRangeM>1.e6) Error=TEXT("DVL requires 0 < minimum < maximum <= 1,000,000 metres.");
    else if (ReferenceRpyFluRad.ContainsNaN()) Error=TEXT("DVL reference RPY must be finite.");
    TSet<int32> Ids;
    for (const auto& B:Beams)
    {
        if (!Error.IsEmpty()) break;
        if (B.Id<0||Ids.Contains(B.Id)) Error=TEXT("DVL beam IDs must be unique nonnegative integers.");
        else if (!FMath::IsFinite(B.ApertureRad)||!FMath::IsFinite(B.TiltRad)||!FMath::IsFinite(B.RotationRad)||B.ApertureRad<=0
            ||FMath::Abs(B.TiltRad)+B.ApertureRad/2>=UE_DOUBLE_PI/2) Error=TEXT("DVL cones must have positive aperture and remain within the downward hemisphere (abs(tilt)+aperture/2 < pi/2).");
        Ids.Add(B.Id);
    }
    if (Error.IsEmpty() && WaterMode!=EDvlTrackingSwitch::Never && (!FMath::IsFinite(WaterNearBoundaryM)||!FMath::IsFinite(WaterFarBoundaryM)||WaterNearBoundaryM<0||WaterFarBoundaryM<=WaterNearBoundaryM||WaterFarBoundaryM>MaximumRangeM||WaterBins<2||WaterBins>256||(WaterSource==EDvlWaterSource::VectorField&&WaterVelocityField.IsNone())))
        Error=TEXT("DVL water mode requires a field name, 2–256 bins, and 0 <= near < far <= maximum range.");
    if(Error.IsEmpty()&&WaterSource==EDvlWaterSource::EnvironmentalDataset&&!WaterDataset.Validate(Error))return false;
    TArray<XoviumSensors::FDvlRay> Rays;
    if (Error.IsEmpty()&&XoviumSensors::BuildDvlScan(*this,Rays,Error) && (Rays.Num()>16384||Rays.Num()*Rate>500000)) Error=TEXT("DVL allows at most 16,384 traced rays per sample and 500,000 per simulation second.");
    return Error.IsEmpty();
}
bool FDvlMeasurement::Validate() const
{
    if (!bValid||uint8(DeviceType)>uint8(EDvlDeviceType::PhasedArray)||Estimates.Num()>2) return false;
    auto Covariance=[](const TArray<double>& C)
    {
        if (C.Num()!=9) return false;
        for (double V:C) if (!FMath::IsFinite(V)) return false;
        return C[0]>=0&&C[4]>=0&&C[8]>=0;
    };
    TSet<EDvlTrackingMode> Modes;
    for (const auto& E:Estimates)
    {
        if (uint8(E.Mode)>uint8(EDvlTrackingMode::WaterMass)||Modes.Contains(E.Mode)||E.VelocityReferenceFrdMps.ContainsNaN()) return false;Modes.Add(E.Mode);
        if(uint8(E.WaterSource)>uint8(EDvlWaterSource::EnvironmentalDataset)||E.WaterFallbackAxisSamples<0||E.WaterFallbackAxisSamples>32*256*3)return false;
        if(!E.WaterDataset.Validate())return false;
        if(E.Mode==EDvlTrackingMode::WaterMass&&E.WaterSource==EDvlWaterSource::EnvironmentalDataset&&E.bDataAvailable&&!E.WaterDataset.bBound)return false;
        if (E.bHasVelocity&&(!Covariance(E.VelocityCovariance)||E.LockedBeams<3)) return false;
        if (E.bHasTarget&&(!FMath::IsFinite(E.TargetRangeM)||E.TargetRangeM<0||!FMath::IsFinite(E.TargetRangeVarianceM2)||E.TargetRangeVarianceM2<0)) return false;
        int32 Locked=0;TSet<int32> Ids;
        for (const auto& B:E.Beams)
        {
            if (B.BeamId<0||Ids.Contains(B.BeamId)||B.AxisReferenceFrd.ContainsNaN()) return false;Ids.Add(B.BeamId);
            if (B.bLocked)
            {
                ++Locked;
                if (!FMath::IsFinite(B.RangeM)||B.RangeM<0||!FMath::IsFinite(B.RangeVarianceM2)||B.RangeVarianceM2<0||B.VelocityReferenceFrdMps.ContainsNaN()||!Covariance(B.VelocityCovariance)) return false;
            }
        }
        if (Locked!=E.LockedBeams) return false;
    }
    return true;
}
