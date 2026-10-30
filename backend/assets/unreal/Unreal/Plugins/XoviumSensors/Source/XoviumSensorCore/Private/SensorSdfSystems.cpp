// Native translation of gz-sim 10.5.0 system interfaces. Source algorithms and
// notices are recorded in Documentation/GazeboCompatibility.rst and NOTICE.
#include "SensorSdfImport.h"
namespace XoviumSensors::Sdf
{
void FImport::Environmental(FElement* S)
{
    auto& E=Config.Environmental;E.DatasetId=Options.EnvironmentalDatasetId;
    E.VectorBasis=EEnvironmentalVectorBasis::GazeboLocal;E.FrameId=Config.Sdf.FrameId;
    E.ScalarVariable=Config.Sdf.Properties.FindRef(TEXT("gz:type")).RightChop(FString(TEXT("environmental_sensor/")).Len());
    FString Output=TEXT("scalar"),Transform=TEXT("GLOBAL");Str(S,"output_format",Output);Str(S,"transform_type",Transform);
    if(Output==TEXT("scalar"))E.Output=EEnvironmentalOutput::Scalar;
    else if(Output==TEXT("vector3"))E.Output=EEnvironmentalOutput::Vector3;
    else Reader.Error(S,TEXT("Environmental output_format must be scalar or vector3; invalid source fallback is not implicit."));
    const TMap<FString,EEnvironmentalTransform> Modes={{TEXT("GLOBAL"),EEnvironmentalTransform::Global},{TEXT("LOCAL"),EEnvironmentalTransform::Local},
        {TEXT("ADD_VELOCITY_GLOBAL"),EEnvironmentalTransform::SubtractVelocityGlobal},{TEXT("ADD_VELOCITY_LOCAL"),EEnvironmentalTransform::SubtractVelocityLocal}};
    if(const auto* Mode=Modes.Find(Transform))E.Transform=*Mode;else Reader.Error(S,TEXT("Unknown environmental transform_type: ")+Transform);
    if(E.Output==EEnvironmentalOutput::Scalar)
    {
        Str(S,"environment_variable",E.ScalarVariable);
        for(const char* Name:{"environment_variable_x","environment_variable_y","environment_variable_z"})SaveText(S,Name,UTF8_TO_TCHAR(Name),TEXT("Vector binding is ignored by the source for scalar output; retained as metadata."));
        if(E.Transform!=EEnvironmentalTransform::Global)
        {Config.Sdf.Properties.Add(TEXT("transform_type"),Transform);E.Transform=EEnvironmentalTransform::Global;Warn(S,TEXT("Gazebo applies transform_type only to vector output; scalar values remain unchanged."));}
    }
    else
    {
        Str(S,"environment_variable_x",E.VariableX);Str(S,"environment_variable_y",E.VariableY);Str(S,"environment_variable_z",E.VariableZ);
        SaveText(S,"environment_variable",TEXT("environment_variable"),TEXT("Scalar binding is ignored by the source for vector output; retained as metadata."));
    }
    Warn(S,TEXT("Environmental values require a registered native dataset. Dataset/world loading is separate from sensor import; missing data produces runtime diagnostics."));
}
void FImport::Plugin(FElement* Root,TArray<FSimSensorConfiguration>& Out)
{
    FString Name,File;Reader.Attribute(Root,"name",Name,true);Reader.Attribute(Root,"filename",File,true);
    const TMap<FString,FString> Supported={{TEXT("gz::sim::systems::LogicalAudioSensorPlugin"),TEXT("gz-sim-logicalaudiosensorplugin-system")},
        {TEXT("gz::sim::systems::TouchPlugin"),TEXT("gz-sim-touchplugin-system")},{TEXT("gz::sim::systems::OpticalTactilePlugin"),TEXT("gz-sim-opticaltactileplugin-system")}};
    const auto* Expected=Supported.Find(Name);
    if(!Expected){Reader.Error(Root,TEXT("Unsupported sensor system-plugin name: ")+Name);return;}
    if(File!=*Expected&&File!=TEXT("lib")+*Expected+TEXT(".so")){Reader.Error(Root,TEXT("System-plugin filename does not match its supported class."));return;}
    auto Initialize=[&](ESimSensorKind Kind,const FString& Id)
    {
        Config=FSimSensorConfiguration();Config.Kind=Kind;Config.SensorId=Options.IdPrefix+Id;Config.SensorName=Id;Config.Seed=Options.Seed;
        Config.bEnabled=Options.bEnabled;Config.UpdateRateHz=Options.PhysicsRateHz;Config.Sdf.bImported=true;Config.Sdf.SourceType=TEXT("plugin");Config.Sdf.ParentFrame=Options.ParentFrame;
        Config.Sdf.Properties.Add(TEXT("plugin.name"),Name);Config.Sdf.Properties.Add(TEXT("plugin.filename"),File);
    };
    if(Name==TEXT("gz::sim::systems::LogicalAudioSensorPlugin"))
    {
        for(const char* Tag:{"source","microphone"})for(auto* E:Reader.Children(Root,Tag))
        {
            const bool Source=FCStringAnsi::Strcmp(Tag,"source")==0;double Id=0;
            Reader.Number(Reader.Child(E,"id",true),Id);
            if(Id<0||Id>MAX_uint32||FMath::FloorToDouble(Id)!=Id){Reader.Error(E,TEXT("Logical audio IDs require unsigned 32-bit integers."));continue;}
            const FString IdText=FString::Printf(TEXT("%.0f"),Id);
            Initialize(ESimSensorKind::LogicalAudio,(Source?TEXT("source_"):TEXT("mic_"))+IdText);
            Config.Sdf.Properties.Add(TEXT("logical_audio.id"),IdText);Config.Sdf.Properties.Add(TEXT("logical_audio.role"),UTF8_TO_TCHAR(Tag));
            Mount(Reader.Child(E,"pose"));auto& A=Config.LogicalAudio;A.bEmit=Source;A.bDetect=!Source;
            if(Source)
            {
                FString Function,Shape;Reader.Text(Reader.Child(E,"attenuation_function",true),Function);Reader.Text(Reader.Child(E,"attenuation_shape",true),Shape);
                if(!Function.TrimStartAndEnd().Equals(TEXT("linear"),ESearchCase::IgnoreCase)||!Shape.TrimStartAndEnd().Equals(TEXT("sphere"),ESearchCase::IgnoreCase))Reader.Error(E,TEXT("Logical audio supports linear attenuation in a sphere only."));
                Reader.Number(Reader.Child(E,"inner_radius",true),A.InnerRadiusM);Reader.Number(Reader.Child(E,"falloff_distance",true),A.FalloffDistanceM);
                Reader.Number(Reader.Child(E,"volume_level",true),A.EmissionVolume);Reader.Boolean(Reader.Child(E,"playing",true),A.bPlayOnStart);
                double Duration=0;Reader.Number(Reader.Child(E,"play_duration",true),Duration);
                if(Duration<0||Duration>MAX_uint32||FMath::FloorToDouble(Duration)!=Duration)Reader.Error(E,TEXT("Logical audio play_duration requires unsigned whole seconds."));
                else A.PlayDurationSeconds=static_cast<int64>(Duration);
            }
            else Num(E,"volume_threshold",A.VolumeThreshold);
            Out.Add(MoveTemp(Config));
            if(Out.Num()>128){Reader.Error(Root,TEXT("A system plugin may create at most 128 managed sensors."));return;}
        }
        if(Out.IsEmpty())Reader.Error(Root,TEXT("Logical audio requires at least one source or microphone."));
        Warn(Root,TEXT("Logical audio sources and microphones become separate managed components at the physics rate; play/stop and detection use the native APIs and typed bus."));
        return;
    }
    if(Name==TEXT("gz::sim::systems::TouchPlugin"))
    {
        Initialize(ESimSensorKind::Touch,TEXT("touch"));Mount(nullptr);
        Reader.Text(Reader.Child(Root,"target",true),Config.Touch.TargetSubstring);Config.Touch.TargetSubstring.TrimStartAndEndInline();
        Reader.Number(Reader.Child(Root,"time",true),Config.Touch.DurationSeconds);Bool(Root,"enabled",Config.Touch.bInitiallyArmed);
        for(auto* E:Reader.Children(Root,"collision")){FString Collision;if(Reader.Text(E,Collision)){Collision.TrimStartAndEndInline();if(Collision.IsEmpty())Reader.Error(E,TEXT("Collision binding cannot be empty."));else Config.Contact.CollisionNames.AddUnique(Collision);}}
        if(Config.Contact.CollisionNames.IsEmpty())Config.Contact.CollisionNames=Options.ContactCollisions;
        if(Config.Contact.CollisionNames.IsEmpty())Reader.Error(Root,TEXT("Touch import needs explicit collision elements or ContactCollisions context; the parent model is not imported."));
        bool Create=false;Bool(Root,"create_contact_sensor_for_collision",Create);Config.Sdf.Properties.Add(TEXT("create_contact_sensor_for_collision"),Create?TEXT("true"):TEXT("false"));
        SaveText(Root,"namespace",TEXT("namespace"),TEXT("Touch namespace retained as metadata; use the native arm/reset APIs and typed events."));
        Warn(Root,TEXT("Touch collision names bind existing native components/tags; the shared Chaos contact provider supplies their measurements. No model collision geometry is created."));
        Out.Add(MoveTemp(Config));return;
    }
    // Optical tactile is a model system whose required depth sensor and collision
    // live outside the plugin XML. Resolve only explicitly supplied dependencies.
    FSimSensorConfiguration Depth;TArray<FSensorSdfDiagnostic> Issues;
    auto DepthContext=Options;DepthContext.OpticalTactileDepthSensor.Reset();
    if(Options.OpticalTactileDepthSensor.IsEmpty())Reader.Error(Root,TEXT("Optical tactile import requires OpticalTactileDepthSensor context containing a standalone depth sensor."));
    else if(!USensorSdfLibrary::ParseSensor(Options.OpticalTactileDepthSensor,DepthContext,Depth,Issues))
        for(const auto& D:Issues)if(D.Severity==ESensorSdfSeverity::Error)Reader.Error(Root,TEXT("Depth sensor ")+D.Path+TEXT(": ")+D.Message);
    for(auto D:Issues)if(D.Severity==ESensorSdfSeverity::Warning){D.Path=Reader.Path(Root)+TEXT("/depth_context")+D.Path;Warnings.Add(MoveTemp(D));}
    if(Depth.Kind!=ESimSensorKind::DepthCamera)Reader.Error(Root,TEXT("Optical tactile requires a depth_camera sensor."));
    if(Options.OpticalTactileSizeM.GetMin()<=0)Reader.Error(Root,TEXT("OpticalTactileSizeM must explicitly describe the positive parent box dimensions."));
    Initialize(ESimSensorKind::OpticalTactile,TEXT("optical_tactile"));auto Metadata=Config.Sdf;Config=Depth;Config.Kind=ESimSensorKind::OpticalTactile;
    Config.SensorId=Options.IdPrefix+TEXT("optical_tactile");Config.SensorName=TEXT("optical_tactile");
    Metadata.DeclaredRateHz=Depth.Sdf.DeclaredRateHz;Metadata.Properties.Add(TEXT("depth_sensor.id"),Depth.SensorId);
    Metadata.Properties.Add(TEXT("depth.topic"),Depth.Sdf.Topic);Metadata.Properties.Add(TEXT("depth.frame_id"),Depth.Sdf.FrameId);
    Metadata.Properties.Add(TEXT("depth.pose.relative_to"),Depth.Sdf.PoseRelativeTo);Metadata.Properties.Add(TEXT("depth.source_type"),Depth.Sdf.SourceType);
    Metadata.Properties.Add(TEXT("depth.always_on"),Depth.Sdf.bAlwaysOn?TEXT("true"):TEXT("false"));
    Metadata.Properties.Add(TEXT("depth.visualize"),Depth.Sdf.bVisualize?TEXT("true"):TEXT("false"));
    Metadata.Properties.Add(TEXT("depth.enable_metrics"),Depth.Sdf.bEnableMetrics?TEXT("true"):TEXT("false"));
    for(const auto& P:Depth.Sdf.Properties)Metadata.Properties.Add(TEXT("depth.")+P.Key,P.Value);
    Config.Sdf=MoveTemp(Metadata);Config.OpticalTactile.SensorSizeM=Options.OpticalTactileSizeM;Config.OpticalTactile.PixelStride=30;
    const auto ParentQ=FluRotation(Options.ParentMount.RotationFluRad);const auto Offset=ParentQ.UnrotateVector(Depth.PositionFluM-Options.ParentMount.PositionFluM);
    if(FMath::Abs(Offset.Y)>1.e-8||FMath::Abs(Offset.Z)>1.e-8||!FluRotation(Depth.RotationFluRad).Equals(ParentQ,1.e-8))Reader.Error(Root,TEXT("Optical tactile depth camera must be aligned with the parent box and offset along negative X."));
    Config.OpticalTactile.CameraOffsetM=-Offset.X;
    bool Enabled=true;Bool(Root,"enabled",Enabled);Config.bEnabled=Options.bEnabled&&Enabled;
    Int(Root,"visualization_resolution",Config.OpticalTactile.PixelStride);Num(Root,"extended_sensing",Config.OpticalTactile.ExtendedSensingM);
    for(const char* Key:{"visualize_forces","visualize_contacts","visualize_sensor"})
    {bool Value=false;Bool(Root,Key,Value);Config.Sdf.Properties.Add(UTF8_TO_TCHAR(Key),Value?TEXT("true"):TEXT("false"));if(Value)Warn(Root,TEXT("Gazebo marker visualization is retained as metadata; native tactile outputs remain available."));}
    double Length=.01;Num(Root,"force_length",Length);if(Length<0)Reader.Error(Root,TEXT("force_length must be nonnegative."));Config.Sdf.Properties.Add(TEXT("force_length"),FString::Printf(TEXT("%.17g"),Length));
    SaveText(Root,"namespace",TEXT("namespace"),TEXT("Optical tactile namespace retained as metadata; native data uses vehicle/sensor routing."));
    Warn(Root,TEXT("The imported native depth capture publishes geometric surface normals. Gazebo contact/force markers and elastic deformation are not part of this measurement."));
    Out.Add(MoveTemp(Config));
}
}
