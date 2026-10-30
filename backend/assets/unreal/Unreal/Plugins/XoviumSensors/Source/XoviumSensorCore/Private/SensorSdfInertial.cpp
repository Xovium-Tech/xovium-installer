#include "SensorSdfImport.h"
namespace XoviumSensors::Sdf
{
void FImport::Inertial(FElement* S)
{
    auto Axes=[&](FElement* E,const FString& Prefix)
    {const char* Names[]={"x","y","z"};for(int32 A=0;A<3;++A)Noise(Reader.Child(Reader.Child(E,Names[A]),"noise"),FName(*(Prefix+UTF8_TO_TCHAR(Names[A]))),A==0?1:-1);};
    if(Config.Kind==ESimSensorKind::Imu)
    {
        auto* E=Reader.Child(S,"imu");Axes(Reader.Child(E,"linear_acceleration"),TEXT("linear_acceleration."));Axes(Reader.Child(E,"angular_velocity"),TEXT("angular_velocity."));
        Bool(E,"enable_orientation",Config.bImuOrientationEnabled);
        if(auto* R=Reader.Child(E,"orientation_reference_frame"))
        {
            FString Mode=TEXT("CUSTOM");Str(R,"localization",Mode);
            FVector Rpy=FVector::ZeroVector;FString Parent;auto* Custom=Reader.Child(R,"custom_rpy");
            if(Custom){TArray<double> V;if(Reader.Vector(Custom,3,V))Rpy=FVector(V[0],V[1],V[2]);Reader.Attribute(Custom,"parent_frame",Parent);}
            if(Mode==TEXT("NED"))Config.ImuOrientationReference=EImuOrientationReference::Ned;
            else if(Mode==TEXT("ENU"))Config.ImuOrientationReference=EImuOrientationReference::Enu;
            else if(Mode==TEXT("NWU"))Config.ImuOrientationReference=EImuOrientationReference::Nwu;
            else if(Mode==TEXT("CUSTOM"))
            {
                if(Parent!=TEXT("world"))Reader.Error(R,TEXT("CUSTOM IMU orientation requires parent_frame='world'; other custom reference parents are unsupported by Gazebo Sensors 10.1.1."));
                else {Config.ImuOrientationReference=EImuOrientationReference::Custom;Config.ImuCustomReferenceRpyNedRad=QuaternionRpy(FluRotation(FVector(UE_DOUBLE_PI,0,UE_DOUBLE_PI/2)).Inverse()*FluRotation(Rpy));}
            }
            else Reader.Error(R,TEXT("Unsupported IMU localization; supported: NED, ENU, NWU, CUSTOM with world parent."));
            if(Custom&&Mode!=TEXT("CUSTOM"))Warn(Custom,TEXT("custom_rpy is inactive for this named orientation reference, as in Gazebo."));
        }
    }
    else if(Config.Kind==ESimSensorKind::Gps)
    {
        auto* E=Reader.Child(S,"navsat");auto* Old=Reader.Child(S,"gps");if(E&&Old)Reader.Error(Old,TEXT("Use one navsat/gps definition."));if(!E)E=Old;
        Config.GpsGeoreference=EGpsGeoreference::Wgs84;
        for(const char* Family:{"position","velocity"})for(const char* Axis:{"horizontal","vertical"})
        {const FString Prefix=UTF8_TO_TCHAR(Family);const FTCHARToUTF8 Tag(*(Prefix+TEXT("_sensing")));Noise(Reader.Child(Reader.Child(Reader.Child(E,Tag.Get()),Axis),"noise"),FName(*(Prefix+TEXT(".")+UTF8_TO_TCHAR(Axis))));}
        if(Config.NoiseModels.Contains(TEXT("position.horizontal")))Warn(E,TEXT("Gazebo NavSat applies horizontal position noise to latitude/longitude degrees despite the schema's metre description; this import preserves the implementation."));
    }
    else if(Config.Kind==ESimSensorKind::Magnetometer)Axes(Reader.Child(S,"magnetometer"),TEXT(""));
    else if(Config.Kind==ESimSensorKind::Barometer||Config.Kind==ESimSensorKind::Airspeed)
    {
        auto* E=Reader.Child(S,Config.Kind==ESimSensorKind::Barometer?"air_pressure":"air_speed");
        Noise(Reader.Child(Reader.Child(E,"pressure"),"noise"),TEXT("pressure"));
        if(Config.Kind==ESimSensorKind::Barometer)if(auto* R=Reader.Child(E,"reference_altitude"))
        {
            double Value=0;if(Reader.Number(R,Value)){Config.Sdf.Properties.Add(TEXT("air_pressure.reference_altitude"),FString::Printf(TEXT("%.17g"),Value));
                Warn(R,TEXT("Gazebo Sensors 10.1.1 ignores reference_altitude at load. Preserved as metadata; native reference stays zero. Configure BarometerReferenceAltitudeM explicitly to opt into the native extension."));}
        }
    }
    else if(Config.Kind==ESimSensorKind::Altimeter)
    {auto* E=Reader.Child(S,"altimeter");for(const char* N:{"vertical_position","vertical_velocity"})Noise(Reader.Child(Reader.Child(E,N),"noise"),FName(UTF8_TO_TCHAR(N)));}
    else if(Config.Kind==ESimSensorKind::ForceTorque)
    {
        auto* E=Reader.Child(S,"force_torque");Axes(Reader.Child(E,"force"),TEXT("force."));Axes(Reader.Child(E,"torque"),TEXT("torque."));
        FString Frame=TEXT("child"),Direction=TEXT("child_to_parent");Str(E,"frame",Frame);Str(E,"measure_direction",Direction);
        if(Frame==TEXT("child"))Config.ForceTorque.Frame=EForceTorqueFrame::Child;
        else if(Frame==TEXT("parent"))Config.ForceTorque.Frame=EForceTorqueFrame::Parent;
        else if(Frame==TEXT("sensor"))Config.ForceTorque.Frame=EForceTorqueFrame::Sensor;
        else Reader.Error(E,TEXT("Force-torque frame must be child, parent or sensor."));
        if(Direction==TEXT("child_to_parent"))Config.ForceTorque.Direction=EForceTorqueDirection::ChildToParent;
        else if(Direction==TEXT("parent_to_child"))Config.ForceTorque.Direction=EForceTorqueDirection::ParentToChild;
        else Reader.Error(E,TEXT("Force-torque direction must be child_to_parent or parent_to_child."));
    }
    else if(Config.Kind==ESimSensorKind::Contact)
    {
        auto* E=Reader.Child(S,"contact",true);auto* Collision=Reader.Child(E,"collision",true);Reader.Text(Collision,Config.CollisionName);Config.CollisionName.TrimStartAndEndInline();
        if(Config.CollisionName.IsEmpty()||Config.CollisionName==TEXT("__default__"))Reader.Error(E,TEXT("Contact import requires the native collision component name or tag."));
        SaveText(E,"topic",TEXT("contact.topic"),TEXT("Contact topic retained as metadata; native contact measurements use the shared sensor bus."));
    }
    else if(Config.Kind==ESimSensorKind::LogicalCamera)
    {
        auto* E=Reader.Child(S,"logical_camera",true);Config.MinRangeM=0;Config.MaxRangeM=1;Config.HorizontalFovRad=1;
        Num(E,"near",Config.MinRangeM);Num(E,"far",Config.MaxRangeM);Num(E,"horizontal_fov",Config.HorizontalFovRad);Num(E,"aspect_ratio",Config.LogicalCamera.AspectRatio);
        Config.LogicalCamera.FrameId=Config.Sdf.FrameId;
    }
}
void FImport::Lidar(FElement* S)
{
    auto* E=Reader.Child(S,"lidar");auto* Old=Reader.Child(S,"ray");if(E&&Old)Reader.Error(Old,TEXT("Use one lidar/ray definition."));if(!E)E=Old;
    Config.HorizontalSamples=640;Config.VerticalSamples=1;Config.HorizontalMinRad=Config.HorizontalMaxRad=Config.VerticalMinRad=Config.VerticalMaxRad=0;
    Config.MinRangeM=Config.MaxRangeM=0;Config.Lidar.FrameId=Config.Sdf.FrameId;
    // Gazebo sees its own model unless explicitly filtered by the scene/provider.
    Config.Lidar.bIgnoreOwner=false;
    auto* Scan=Reader.Child(E,"scan");
    auto Axis=[&](const char* Name,int32& Samples,double& Min,double& Max)
    {
        auto* A=Reader.Child(Scan,Name);Int(A,"samples",Samples);Num(A,"min_angle",Min);Num(A,"max_angle",Max);
        double Resolution=1;Num(A,"resolution",Resolution);
        if(Resolution!=1)Reader.Error(A,TEXT("Scan resolution other than 1 requires interpolation not supported by this native importer."));
    };
    Axis("horizontal",Config.HorizontalSamples,Config.HorizontalMinRad,Config.HorizontalMaxRad);
    Axis("vertical",Config.VerticalSamples,Config.VerticalMinRad,Config.VerticalMaxRad);
    auto* Range=Reader.Child(E,"range");Num(Range,"min",Config.MinRangeM);Num(Range,"max",Config.MaxRangeM);
    if(auto* R=Reader.Child(Range,"resolution")){double Value=0;if(Reader.Number(R,Value)){if(Value<0)Reader.Error(R,TEXT("Range resolution must be nonnegative."));Config.Sdf.Properties.Add(TEXT("lidar.range.resolution"),FString::Printf(TEXT("%.17g"),Value));if(Value!=0)Warn(R,TEXT("Gazebo Sensors 10.1.1 does not quantize ranges using range/resolution; retained as metadata."));}}
    if(auto* N=Reader.Child(E,"noise"))
    {
        FSensorNoiseConfiguration NoiseConfig;FString Type=TEXT("gaussian");Str(N,"type",Type);
        if(Type==TEXT("gaussian"))NoiseConfig.Type=ESensorNoiseType::Gaussian;
        else if(Type!=TEXT("none"))Reader.Error(N,TEXT("Lidar image/range noise supports only none or gaussian."));
        Num(N,"mean",NoiseConfig.Mean);Num(N,"stddev",NoiseConfig.StdDev);Config.NoiseModels.Add(TEXT("range"),NoiseConfig);
    }
    if(auto* M=Reader.Child(E,"visibility_mask"))
    {
        double Mask=4294967295.;if(Reader.Number(M,Mask))
        {
            if(Mask<0||Mask>4294967295.||FMath::FloorToDouble(Mask)!=Mask)Reader.Error(M,TEXT("Visibility mask must be an unsigned 32-bit integer."));
            else if(Config.Kind==ESimSensorKind::GpuLidar)Config.GpuLidar.VisibilityMask=static_cast<int64>(Mask);
            else if(Mask!=4294967295.)Reader.Error(M,TEXT("CPU lidar filters collision channels, not rendering visibility masks."));
        }
    }
}
}
