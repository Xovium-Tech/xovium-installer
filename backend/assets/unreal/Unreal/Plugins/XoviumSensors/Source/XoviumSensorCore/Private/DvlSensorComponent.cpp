// DVL tracking/beam sampling adapted from gz-sensors DopplerVelocityLog.cc,
// Copyright 2022 Open Source Robotics Foundation, Apache-2.0. See ThirdParty/NOTICE.
#include "DvlSensorComponent.h"
#include <limits>
#include "SensorWorldSubsystem.h"
#include "EnvironmentalDatasetAsset.h"
#include "Engine/World.h"
#include "Components/PrimitiveComponent.h"
#include "GameFramework/Actor.h"
#include "DrawDebugHelpers.h"
THIRD_PARTY_INCLUDES_START
#include <Eigen/Core>
#include <Eigen/SVD>
THIRD_PARTY_INCLUDES_END

namespace
{
struct FDvlResources : FSensorPreparedResources
{TArray<XoviumSensors::FDvlRay> Rays;TSharedPtr<const FCompiledSensorEnvironmentalDataset> Dataset;};
using FMatrix3=Eigen::Matrix<double,3,3,Eigen::RowMajor>;
TArray<double> Covariance(const FMatrix3& M) { TArray<double> A;A.Append(M.data(),9);return A; }
double Variance(const FSimSensorConfiguration& C,FName Channel)
{
    const auto* N=C.NoiseModels.Find(Channel);return FMath::Square(N?(N->Type==ESensorNoiseType::None?0:N->StdDev):C.NoiseStdDev);
}
void Solve(FDvlTrackingMeasurement& M,const TArray<FVector>& Axes,const TArray<double>& Speeds,double NoiseVariance)
{
    if (Axes.Num()<3) { M.Diagnostic=TEXT("Fewer than three beams are locked; no velocity estimate."); return; }
    Eigen::MatrixXd B(Axes.Num(),3);Eigen::VectorXd S(Axes.Num());
    for (int32 I=0;I<Axes.Num();++I) { B.row(I)=Eigen::Vector3d(Axes[I].X,Axes[I].Y,Axes[I].Z);S(I)=Speeds[I]; }
    const Eigen::JacobiSVD<Eigen::MatrixXd> Svd(B,Eigen::ComputeThinU|Eigen::ComputeThinV);
    if (Svd.rank()<3) { M.Diagnostic=TEXT("Locked beams do not span three axes; velocity is unobservable."); return; }
    const Eigen::Vector3d V=Svd.solve(S);const Eigen::MatrixXd Inverse=Svd.solve(Eigen::MatrixXd::Identity(Axes.Num(),Axes.Num()));
    M.VelocityReferenceFrdMps=FVector(V.x(),V.y(),V.z());M.VelocityCovariance=Covariance(Inverse*NoiseVariance*Inverse.transpose());M.bHasVelocity=true;
}
double Score(const FDvlTrackingMeasurement& M,bool UseVariance)
{
    if (UseVariance) return M.bHasVelocity?-(M.VelocityCovariance[0]+M.VelocityCovariance[4]+M.VelocityCovariance[8]):-std::numeric_limits<double>::infinity();
    return M.LockedBeams;
}
}
bool UDvlSensorComponent::PrepareConfiguration(const FSimSensorConfiguration& C,TSharedPtr<FSensorPreparedResources>& R,FString& Error) const
{
    auto Prepared=MakeShared<FDvlResources>();if(!C.Dvl.Validate(C.UpdateRateHz,Error))return false;
    if(!XoviumSensors::BuildDvlScan(C.Dvl,Prepared->Rays,Error))return false;
    if(C.Dvl.WaterSource==EDvlWaterSource::EnvironmentalDataset)
    {
        const auto& D=C.Dvl.WaterDataset;
        if(!D.DatasetFile.IsEmpty()||!D.DatasetAsset.IsEmpty())
        {
            if(!XoviumSensors::LoadEnvironmentalDataset(D.DatasetFile,D.DatasetAsset,Prepared->Dataset,Error,D.FileFormat==EEnvironmentalFileFormat::Csv?&D.Csv:nullptr)
                ||!D.ValidateVariables(*Prepared->Dataset,Error))return false;
        }
        else if(GetWorld())if(auto* Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>())if(auto Data=Bus->GetEnvironmentalDataset(D.DatasetId))
        {
            if(!D.ValidateVariables(*Data,Error)
                &&!(WaterBinding.GetStatus().bBound&&D.SameBindings(Configuration.Dvl.WaterDataset)))return false;
            Error.Reset();
        }
    }
    R=Prepared;return true;
}
void UDvlSensorComponent::ApplyPreparedResources(TSharedPtr<FSensorPreparedResources> R)
{
    auto Prepared=StaticCastSharedPtr<FDvlResources>(R);Rays=MoveTemp(Prepared->Rays);OwnedWaterDataset=MoveTemp(Prepared->Dataset);
    if(Configuration.Dvl.WaterSource!=EDvlWaterSource::EnvironmentalDataset)WaterBinding.Reset();
}
void UDvlSensorComponent::PreparePhysicsState(const FSensorPhysicsState&)
{
    if(Configuration.Dvl.WaterSource!=EDvlWaterSource::EnvironmentalDataset)return;
    auto Data=OwnedWaterDataset;
    if(!Data&&GetWorld())if(auto* Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>())Data=Bus->GetEnvironmentalDataset(Configuration.Dvl.WaterDataset.DatasetId);
    WaterBinding.Bind(Configuration.Dvl.WaterDataset,MoveTemp(Data));
}
void UDvlSensorComponent::ReleaseResources()
{Rays.Reset();OwnedWaterDataset.Reset();WaterBinding.Reset();Super::ReleaseResources();}
bool UDvlSensorComponent::SampleWaterVelocity(const FSensorPhysicsState& S,FVector P,FVector& Out,int32& FallbackAxes,FString& Error)
{
    FallbackAxes=0;Error.Reset();
    if(!S.IsValid()||P.ContainsNaN()){Error=TEXT("Invalid DVL water lookup state or position.");return false;}
    if(Configuration.Dvl.WaterSource==EDvlWaterSource::EnvironmentalDataset)
    {PreparePhysicsState(S);return WaterBinding.Sample(S,P,Out,FallbackAxes,Error);}
    auto* Bus=GetWorld()?GetWorld()->GetSubsystem<USensorWorldSubsystem>():nullptr;
    if(!Bus||!Bus->HasVectorField(Configuration.Dvl.WaterVelocityField)){Error=TEXT("DVL water vector field is unavailable.");return false;}
    FVector Value=FVector::ZeroVector;
    if(!Bus->SampleVectorField(Configuration.Dvl.WaterVelocityField,P,S.TimeUs*1.e-6,Value))FallbackAxes=3;
    Out=Value;return true;
}
TArray<FDvlBeamTarget> UDvlSensorComponent::QueryDvlTargets(const FSensorPhysicsState& S)
{
    TArray<FDvlBeamTarget> Targets;for (const auto& B:Configuration.Dvl.Beams) { FDvlBeamTarget T;T.BeamId=B.Id;Targets.Add(T); }
    auto* W=GetWorld();if (!W) return Targets;
    const auto Origin=XoviumSensors::MountPosition(S,Configuration);const auto Q=XoviumSensors::MountAttitude(S,Configuration);
    const auto& C=Configuration.Dvl;FCollisionQueryParams Query(SCENE_QUERY_STAT(XoviumDvl),true,GetOwner());
    for (const auto& Ray:Rays)
    {
        FHitResult Hit;const auto Direction=Q.RotateVector(Ray.DirectionFrd);
        if (!W->LineTraceSingleByChannel(Hit,XoviumSensors::NedToUnreal(Origin),XoviumSensors::NedToUnreal(Origin+Direction*C.MaximumRangeM),ECC_Visibility,Query)) continue;
        const double Range=static_cast<float>(Hit.Distance*.01);if (Range<C.MinimumRangeM||Range>C.MaximumRangeM) continue;
        auto& T=Targets[Ray.BeamIndex];if (T.bHit&&T.RangeM<=Range) continue;
        T.bHit=true;T.RangeM=Range;T.PositionNedM=XoviumSensors::UnrealToNed(Hit.ImpactPoint);
        if (auto* Component=Hit.GetComponent())
        {
            T.TargetComponent=Component->GetPathName();
            const auto Velocity=Component->GetPhysicsLinearVelocityAtPoint(Hit.ImpactPoint,Hit.BoneName);
            T.VelocityNedMps=XoviumSensors::UnrealToNed(Velocity.IsNearlyZero()&&!Component->IsSimulatingPhysics(Hit.BoneName)?Component->GetComponentVelocity():Velocity);
        }
    }
    if (C.bVisualizeBeams) for (int32 I=0;I<Targets.Num();++I)
    {
        const auto& T=Targets[I];const auto End=T.bHit?T.PositionNedM:Origin+Q.RotateVector(XoviumSensors::DvlBeamAxisFrd(C.Beams[I]))*C.MaximumRangeM;
        DrawDebugLine(W,XoviumSensors::NedToUnreal(Origin),XoviumSensors::NedToUnreal(End),T.bHit?FColor::Green:FColor::Red,false,1/Configuration.UpdateRateHz,0,1);
    }
    return Targets;
}
FDvlMeasurement UDvlSensorComponent::CalculateDvl(const FSensorPhysicsState& S,const TArray<FDvlBeamTarget>& Targets)
{
    const auto& C=Configuration.Dvl;FDvlMeasurement Out;Out.DeviceType=C.DeviceType;
    if(!S.IsValid()){SetDiagnostic(TEXT("Invalid DVL physics state."));Out.bValid=false;return Out;}
    if (Targets.Num()!=C.Beams.Num()) { SetDiagnostic(TEXT("DVL requires one target record per configured beam."));Out.bValid=false;return Out; }
    for (int32 I=0;I<Targets.Num();++I)
    {
        const auto& T=Targets[I];if (T.BeamId!=C.Beams[I].Id||(T.bHit&&(!FMath::IsFinite(T.RangeM)||T.RangeM<C.MinimumRangeM||T.RangeM>C.MaximumRangeM||T.PositionNedM.ContainsNaN()||T.VelocityNedMps.ContainsNaN())))
        { SetDiagnostic(TEXT("Invalid DVL target identity, range or kinematic state."));Out.bValid=false;return Out; }
    }
    const auto Position=XoviumSensors::MountPosition(S,Configuration),Velocity=XoviumSensors::MountVelocity(S,Configuration);const auto Q=XoviumSensors::MountAttitude(S,Configuration);
    const auto ReferenceToSensor=XoviumSensors::FluRotationToFrd(XoviumSensors::RpyRotation(C.ReferenceRpyFluRad));
    auto* Bus=GetWorld()?GetWorld()->GetSubsystem<USensorWorldSubsystem>():nullptr;
    PreparePhysicsState(S);
    auto Track=[&](EDvlTrackingMode Mode)
    {
        FDvlTrackingMeasurement M;M.Mode=Mode;const bool Water=Mode==EDvlTrackingMode::WaterMass;
        const FName Channel=Water?TEXT("water_mass"):TEXT("bottom");const double NoiseVariance=Variance(Configuration,Channel);
        if(Water)
        {
            M.WaterSource=C.WaterSource;
            if(C.WaterSource==EDvlWaterSource::EnvironmentalDataset)
            {
                const bool Available=WaterBinding.BeginSample(S,M.Diagnostic);M.WaterDataset=WaterBinding.GetStatus();
                if(!Available){M.bDataAvailable=false;return M;}
            }
            else if(!Bus||!Bus->HasVectorField(C.WaterVelocityField))
            {M.bDataAvailable=false;M.Diagnostic=TEXT("Water velocity field is unavailable: ")+C.WaterVelocityField.ToString();return M;}
        }
        TArray<FVector> Axes;TArray<double> Speeds;
        for (int32 I=0;I<C.Beams.Num();++I)
        {
            const auto Axis=XoviumSensors::DvlBeamAxisFrd(C.Beams[I]);const auto RefAxis=ReferenceToSensor.UnrotateVector(Axis);const auto& Target=Targets[I];
            FDvlBeamMeasurement B;B.BeamId=C.Beams[I].Id;B.AxisReferenceFrd=RefAxis;
            double Speed=0,BeamVariance=NoiseVariance;
            if (Water)
            {
                if (Target.bHit&&FMath::Abs(Target.RangeM*Axis.Z)<C.WaterFarBoundaryM) { M.Beams.Add(B);continue; }
                const double Scale=1/Axis.Z;B.RangeM=Scale*(C.WaterNearBoundaryM+C.WaterFarBoundaryM)/2;B.RangeVarianceM2=FMath::Square(Scale*(C.WaterFarBoundaryM-C.WaterNearBoundaryM))/12;
                double Rss=0;
                for (int32 J=0;J<C.WaterBins;++J)
                {
                    const double Offset=C.WaterNearBoundaryM+(J+.5)*(C.WaterFarBoundaryM-C.WaterNearBoundaryM)/C.WaterBins;
                    const FVector SamplePosition=Position+Q.RotateVector(Axis*Scale*Offset);FVector WaterVelocity=FVector::ZeroVector;
                    if(C.WaterSource==EDvlWaterSource::EnvironmentalDataset)
                    {
                        int32 Missing=0;FString Error;
                        if(!WaterBinding.Sample(S,SamplePosition,WaterVelocity,Missing,Error))
                        {
                            FDvlTrackingMeasurement Failed;Failed.Mode=Mode;Failed.bDataAvailable=false;Failed.WaterSource=C.WaterSource;
                            Failed.WaterDataset=WaterBinding.GetStatus();Failed.Diagnostic=Error;return Failed;
                        }
                        M.WaterFallbackAxisSamples+=Missing;
                    }
                    else if(!Bus->SampleVectorField(C.WaterVelocityField,SamplePosition,S.TimeUs*1.e-6,WaterVelocity))M.WaterFallbackAxisSamples+=3;
                    double Sample=FVector::DotProduct(Q.UnrotateVector(Velocity-WaterVelocity),Axis);
                    const double Noisy=ApplyConfiguredNoise(Channel,Sample,0,Configuration.NoiseStdDev);if (C.bApplyWaterNoise) Sample=Noisy;
                    const double Old=Speed;Speed=(Sample+J*Old)/(J+1);Rss+=(Sample-Old)*(Sample-Speed);
                }
                BeamVariance=Rss/(C.WaterBins-1);
            }
            else
            {
                if (!Target.bHit) { M.Beams.Add(B);continue; }
                B.RangeM=Target.RangeM;B.TargetComponent=Target.TargetComponent;
                Speed=ApplyConfiguredNoise(Channel,FVector::DotProduct(Q.UnrotateVector(Velocity-Target.VelocityNedMps),Axis),0,Configuration.NoiseStdDev);
            }
            B.bLocked=true;B.VelocityReferenceFrdMps=RefAxis*Speed;const Eigen::Vector3d A(RefAxis.X,RefAxis.Y,RefAxis.Z);B.VelocityCovariance=Covariance(BeamVariance*A*A.transpose());
            if (!M.bHasTarget||B.RangeM<M.TargetRangeM) { M.bHasTarget=true;M.TargetRangeM=B.RangeM;M.TargetRangeVarianceM2=B.RangeVarianceM2; }
            ++M.LockedBeams;Axes.Add(RefAxis);Speeds.Add(Speed);M.Beams.Add(MoveTemp(B));
        }
        Solve(M,Axes,Speeds,NoiseVariance);
        if(Water)
        {
            if(!M.WaterDataset.Diagnostic.IsEmpty())M.Diagnostic+=TEXT(" ")+M.WaterDataset.Diagnostic;
            if(M.WaterFallbackAxisSamples)M.Diagnostic+=FString::Printf(TEXT(" %d axis/bin lookups outside spatial/time support used zero current."),M.WaterFallbackAxisSamples);
            M.Diagnostic.TrimStartAndEndInline();
        }
        return M;
    };
    FDvlTrackingMeasurement Bottom,Water;Bottom.Mode=EDvlTrackingMode::Bottom;Water.Mode=EDvlTrackingMode::WaterMass;
    if (C.BottomMode!=EDvlTrackingSwitch::Never) Bottom=Track(EDvlTrackingMode::Bottom);
    if (C.WaterMode!=EDvlTrackingSwitch::Never) Water=Track(EDvlTrackingMode::WaterMass);
    const bool UseVariance=Bottom.bHasVelocity||Water.bHasVelocity;const bool BottomWins=Score(Bottom,UseVariance)>=Score(Water,UseVariance);
    if (C.BottomMode==EDvlTrackingSwitch::Always||(C.BottomMode==EDvlTrackingSwitch::Best&&BottomWins)) Out.Estimates.Add(MoveTemp(Bottom));
    if (C.WaterMode==EDvlTrackingSwitch::Always||(C.WaterMode==EDvlTrackingSwitch::Best&&!BottomWins)) Out.Estimates.Add(MoveTemp(Water));
    return Out;
}
void UDvlSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& S)
{ PublishDvlMeasurement(CalculateDvl(S,QueryDvlTargets(S))); }
