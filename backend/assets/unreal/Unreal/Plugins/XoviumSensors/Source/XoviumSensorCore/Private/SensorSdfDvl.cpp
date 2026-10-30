#include "SensorSdfImport.h"
namespace XoviumSensors::Sdf
{
void FImport::Dvl(FElement* S)
{
    auto* E=Reader.Child(S,"gz:dvl",true);auto& D=Config.Dvl;D.Beams.Reset();D.BottomMode=D.WaterMode=EDvlTrackingSwitch::Never;
    FString Type=TEXT("piston");Str(E,"type",Type);
    if(Type==TEXT("piston"))D.DeviceType=EDvlDeviceType::Piston;
    else if(Type==TEXT("phased_array"))D.DeviceType=EDvlDeviceType::PhasedArray;
    else Reader.Error(E,TEXT("DVL type must be piston or phased_array."));
    Num(E,"minimum_range",D.MinimumRangeM);Num(E,"maximum_range",D.MaximumRangeM);Num(E,"resolution",D.Resolution);
    auto* Arrangement=Reader.Child(E,"arrangement",true);FString Degrees=TEXT("false");Reader.Attribute(Arrangement,"degrees",Degrees);
    const bool UseDegrees=Degrees.Equals(TEXT("true"),ESearchCase::IgnoreCase)||Degrees==TEXT("1");
    if(!UseDegrees&&!Degrees.Equals(TEXT("false"),ESearchCase::IgnoreCase)&&Degrees!=TEXT("0"))Reader.Error(Arrangement,TEXT("DVL degrees must be a boolean."));
    int32 NextId=0;
    for(auto* B:Reader.Children(Arrangement,"beam"))
    {
        FDvlBeamConfiguration Beam;Beam.Id=NextId;Beam.ApertureRad=UE_DOUBLE_PI/2;Beam.RotationRad=Beam.TiltRad=0;
        FString Id;if(Reader.Attribute(B,"id",Id))
        {double Value=0;if(!FReader::StrictNumber(Id,Value)||Value<0||Value>=MAX_int32||FMath::FloorToDouble(Value)!=Value)Reader.Error(B,TEXT("DVL beam ID must be a nonnegative integer below INT_MAX."));else Beam.Id=static_cast<int32>(Value);}
        Num(B,"aperture",Beam.ApertureRad);Num(B,"rotation",Beam.RotationRad);Num(B,"tilt",Beam.TiltRad);
        const double Scale=UseDegrees?UE_DOUBLE_PI/180:1;
        auto Normalize=[&](double Value){return FMath::Atan2(FMath::Sin(Value*Scale),FMath::Cos(Value*Scale));};
        Beam.ApertureRad=Normalize(Beam.ApertureRad);Beam.RotationRad=Normalize(Beam.RotationRad);Beam.TiltRad=Normalize(Beam.TiltRad);
        D.Beams.Add(Beam);NextId=Beam.Id+1;
    }
    auto* Tracking=Reader.Child(E,"tracking",true);
    auto Mode=[&](const char* Tag,EDvlTrackingSwitch& Switch,FName Channel)
    {
        auto* M=Reader.Child(Tracking,Tag);if(!M)return M;
        FString When=TEXT("always");Str(M,"when",When);
        if(When==TEXT("always"))Switch=EDvlTrackingSwitch::Always;else if(When==TEXT("never"))Switch=EDvlTrackingSwitch::Never;else if(When==TEXT("best"))Switch=EDvlTrackingSwitch::Best;else Reader.Error(M,TEXT("DVL tracking when must be always, never or best."));
        Noise(Reader.Child(M,"noise"),Channel);
        if(const auto* N=Config.NoiseModels.Find(Channel);N&&N->Type!=ESensorNoiseType::Gaussian)Reader.Error(M,TEXT("Gazebo DVL accepts gaussian tracking noise only."));
        bool Visualize=false;Bool(M,"visualize",Visualize);D.bVisualizeBeams|=Visualize;return M;
    };
    Mode("bottom_mode",D.BottomMode,TEXT("bottom"));auto* Water=Mode("water_mass_mode",D.WaterMode,TEXT("water_mass"));
    if(Water)
    {
        D.WaterSource=EDvlWaterSource::EnvironmentalDataset;auto* Velocity=Reader.Child(Water,"water_velocity",D.WaterMode!=EDvlTrackingSwitch::Never);
        D.WaterDataset.VariableX.Reset();D.WaterDataset.VariableY.Reset();D.WaterDataset.VariableZ.Reset();
        Str(Velocity,"x",D.WaterDataset.VariableX);Str(Velocity,"y",D.WaterDataset.VariableY);Str(Velocity,"z",D.WaterDataset.VariableZ);
        // A disabled water mode need not bind a dataset. Retain explicitly supplied
        // columns, but avoid imposing native active-source validation on absent data.
        if(D.WaterMode==EDvlTrackingSwitch::Never&&!Velocity)D.WaterSource=EDvlWaterSource::VectorField;
        D.WaterNearBoundaryM=.2*D.MaximumRangeM;D.WaterFarBoundaryM=.8*D.MaximumRangeM;
        auto* Bounds=Reader.Child(Water,"boundaries");Num(Bounds,"near",D.WaterNearBoundaryM);Num(Bounds,"far",D.WaterFarBoundaryM);Int(Water,"bins",D.WaterBins);
        if(D.WaterMode!=EDvlTrackingSwitch::Never)Warn(Water,TEXT("DVL columns bind to the native shared 'water_velocity' dataset. Register environmental data separately; world/system-plugin data loading is not part of sensor import."));
        if(Config.NoiseModels.Contains(TEXT("water_mass")))Warn(Water,TEXT("Gazebo DVL discards the sampled water-noise result; native bApplyWaterNoise remains false for source compatibility."));
    }
    D.bVisualizeBeams|=Config.Sdf.bVisualize;
    if(auto* Ref=Reader.Child(E,"reference_frame"))
    {
        TArray<double> Values;if(Reader.Vector(Ref,6,Values))
        {D.ReferenceRpyFluRad=FVector(Values[3],Values[4],Values[5]);if(Values[0]!=0||Values[1]!=0||Values[2]!=0)Warn(Ref,TEXT("DVL reference_frame translation is unused by Gazebo; only its rotation affects output."));}
    }
}
}
