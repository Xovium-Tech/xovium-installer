#include "SensorLidarTypes.h"
#include "SensorTypes.h"
#include <cmath>
#include "Dom/JsonObject.h"

bool FLidarConfiguration::Validate(FString& Error) const
{
    if(FrameId.Len()>256 || FrameId.Contains(TEXT("\n")) || FrameId.Contains(TEXT("\r")))
        Error=TEXT("LiDAR frame ID must be at most 256 characters, without line breaks.");
    else if(uint8(CollisionChannel)>=uint8(ECC_MAX) || CollisionChannel==ECC_OverlapAll_Deprecated)
        Error=TEXT("LiDAR collision channel must be a valid Unreal trace channel.");
    return Error.IsEmpty();
}

bool FLidarConfiguration::LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error)
{
    Error.Reset();if(!Json){Error=TEXT("LiDAR configuration must be a JSON object.");return false;}
    auto Candidate=*this;TSet<FName> Seen;
    for(const auto& Entry:Json->Values)
    {
        const FName Key(*Entry.Key);bool Valid=false;
        if(!Seen.Contains(Key)&&Entry.Value.IsValid()&&!Entry.Value->IsNull())
        {
            Seen.Add(Key);
            if(Key==TEXT("FrameId"))Valid=Entry.Value->Type==EJson::String&&Entry.Value->TryGetString(Candidate.FrameId);
            else if(Key==TEXT("bPublishPointCloud"))Valid=Entry.Value->Type==EJson::Boolean&&Entry.Value->TryGetBool(Candidate.bPublishPointCloud);
            else if(Key==TEXT("bIgnoreOwner"))Valid=Entry.Value->Type==EJson::Boolean&&Entry.Value->TryGetBool(Candidate.bIgnoreOwner);
            else if(Key==TEXT("bTraceComplex"))Valid=Entry.Value->Type==EJson::Boolean&&Entry.Value->TryGetBool(Candidate.bTraceComplex);
            else if(Key==TEXT("CollisionChannel"))
            {
                FString Name;
                if(Entry.Value->Type==EJson::String&&Entry.Value->TryGetString(Name))
                {
                    const int64 Value=StaticEnum<ECollisionChannel>()->GetValueByNameString(Name);
                    Valid=Value>=0&&Value<ECC_MAX&&Value!=ECC_OverlapAll_Deprecated;
                    if(Valid)Candidate.CollisionChannel=static_cast<ECollisionChannel>(Value);
                }
            }
        }
        if(!Valid){Error=TEXT("Unknown, duplicate or invalid LiDAR configuration field: ")+Entry.Key;return false;}
    }
    if(!Candidate.Validate(Error))return false;*this=MoveTemp(Candidate);return true;
}

bool FLidarMeasurement::MatchesConfiguration(const FSimSensorConfiguration& C) const
{
    if (bHardwareRayTraced != (C.Kind == ESimSensorKind::RayLidar)) return false;
    if (bHardwareRayTraced)
    {
        int32 Index=0;
        for (int32 Beam=0; Beam<RangesM.Num(); ++Beam)
        {
            const FLidarEcho* Primary=nullptr;
            while (Echoes.IsValidIndex(Index) && Echoes[Index].BeamIndex==Beam)
            {
                const auto& Echo=Echoes[Index++];
                if (Echo.ReturnNumber>C.RayLidar.MaxReturns) return false;
                if (!Primary || (C.RayLidar.bStrongest && Echo.Intensity>Primary->Intensity)) Primary=&Echo;
            }
            if (Primary ? (!Intensities.IsValidIndex(Beam) || Primary->RangeM!=RangesM[Beam] ||
                           Primary->Intensity!=Intensities[Beam]) : FMath::IsFinite(RangesM[Beam])) return false;
        }
        if (Index!=Echoes.Num()) return false;
    }
    return bHasScanMetadata && bGpuRendered==(C.Kind==ESimSensorKind::GpuLidar)
        && (!bGpuRendered||C.GpuLidar.FaceSize==0||C.GpuLidar.FaceSize==RenderFaceSize) && HorizontalSamples==C.HorizontalSamples && VerticalSamples==C.VerticalSamples
        && MinRangeM==C.MinRangeM && MaxRangeM==C.MaxRangeM
        && HorizontalMinRad==C.HorizontalMinRad && HorizontalMaxRad==C.HorizontalMaxRad
        && VerticalMinRad==C.VerticalMinRad && VerticalMaxRad==C.VerticalMaxRad
        && FrameId==(C.Lidar.FrameId.IsEmpty()?C.SensorId:C.Lidar.FrameId)
        && PointCloudData.IsEmpty()!=C.Lidar.bPublishPointCloud;
}

bool FLidarMeasurement::Validate() const
{
    const int64 Count=int64(HorizontalSamples)*VerticalSamples;
    if(HorizontalSamples<1 || VerticalSamples<1 || Count>16384 || Count!=RangesM.Num()
        || PointsFrdM.Num()!=Count || Hits.Num()!=Count) return false;
    if ((!bHardwareRayTraced && !Echoes.IsEmpty()) ||
        (bHardwareRayTraced && (bGpuRendered || !bHasScanMetadata || Echoes.Num()>Count*4))) return false;
    if(!bHasScanMetadata)
    {
        for(int32 I=0;I<Count;++I) if(!FMath::IsFinite(RangesM[I]) || PointsFrdM[I].ContainsNaN()) return false;
        return true;
    }
    auto C=XoviumSensors::Defaults(ESimSensorKind::Lidar); C.SensorId=TEXT("validate"); C.UpdateRateHz=.01;
    C.HorizontalSamples=HorizontalSamples; C.VerticalSamples=VerticalSamples;
    C.HorizontalMinRad=HorizontalMinRad; C.HorizontalMaxRad=HorizontalMaxRad;
    C.VerticalMinRad=VerticalMinRad; C.VerticalMaxRad=VerticalMaxRad;
    C.MinRangeM=MinRangeM; C.MaxRangeM=MaxRangeM; C.Lidar.FrameId=FrameId; FString Error;
    if(!C.Validate(Error) || TimeUs<0 || FrameId.IsEmpty() || PositionNedM.ContainsNaN()
        || SensorFrdToNed.ContainsNaN() || !SensorFrdToNed.IsNormalized() || Intensities.Num()!=Count
        || HorizontalStepRad!=(HorizontalSamples>1?(HorizontalMaxRad-HorizontalMinRad)/(HorizontalSamples-1):0)
        || VerticalStepRad!=(VerticalSamples>1?(VerticalMaxRad-VerticalMinRad)/(VerticalSamples-1):0)
        || PointStep!=18 || RowStep!=HorizontalSamples*18
        || (!PointCloudData.IsEmpty() && PointCloudData.Num()!=Count*18)) return false;
    if(SkippedCaptures<0||DeliveryTimeUs<0||(DeliveryTimeUs>0&&DeliveryTimeUs<TimeUs)
        ||(bGpuRendered&&(RenderFaceSize<128||RenderFaceSize>1024||!FMath::IsPowerOfTwo(RenderFaceSize))))return false;
    int32 EchoIndex=0;
    bool Dense=true;
    for(int32 I=0;I<Count;++I)
    {
        const double Range=RangesM[I]; const bool Finite=FMath::IsFinite(Range);
        if(std::isnan(Range) || Hits[I]!=Finite || !FMath::IsFinite(Intensities[I])
            || !FMath::IsFinite(float(Intensities[I])) || PointsFrdM[I].ContainsNaN()) return false;
        if(Finite && (Range<MinRangeM || Range>MaxRangeM)) return false;
        Dense&=Finite;
        const int32 H=I%HorizontalSamples,V=I/HorizontalSamples;
        const double Yaw=HorizontalMinRad+H*HorizontalStepRad,Pitch=VerticalMinRad+V*VerticalStepRad;
        const FVector Direction(FMath::Cos(Pitch)*FMath::Cos(Yaw),-FMath::Cos(Pitch)*FMath::Sin(Yaw),-FMath::Sin(Pitch));
        if (bHardwareRayTraced)
        {
            double Previous=0;
            int32 Number=0;
            while (Echoes.IsValidIndex(EchoIndex) && Echoes[EchoIndex].BeamIndex==I)
            {
                const auto& E=Echoes[EchoIndex++];
                if (E.ReturnNumber!=++Number || Number>4 || !FMath::IsFinite(E.RangeM) ||
                    E.RangeM<Previous || E.RangeM<MinRangeM || E.RangeM>MaxRangeM ||
                    !FMath::IsFinite(E.Intensity) || E.Intensity<=0 || E.PointFrdM.ContainsNaN() ||
                    !E.PointFrdM.Equals(Direction*E.RangeM,1.e-8)) return false;
                Previous=E.RangeM;
            }
            if (Finite!=(Number>0)) return false;
        }
        if(Finite ? !PointsFrdM[I].Equals(Direction*Range,1.e-8) : !PointsFrdM[I].IsZero()) return false;
        if(!PointCloudData.IsEmpty())
        {
            float Values[4]; uint16 Ring; const uint8* Data=PointCloudData.GetData()+I*18;
            FMemory::Memcpy(Values,Data,16); FMemory::Memcpy(&Ring,Data+16,2);
            if(Ring!=V || Values[3]!=float(Intensities[I])) return false;
            for(int32 Axis=0;Axis<3;++Axis)
            {
                const float Expected=float(Direction[Axis]*Range);
                if(!(std::isnan(Expected)?std::isnan(Values[Axis]):Values[Axis]==Expected)) return false;
            }
        }
    }
    return bIsDense==Dense && EchoIndex==Echoes.Num();
}
