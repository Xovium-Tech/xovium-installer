// Configuration behavior references PX4-SITL_gazebo-classic's
// gazebo_opticalflow_plugin.cpp (OSRF 2012-2015, Apache-2.0).
// Native translation; no plugin binary is loaded. See Documentation/OpticalFlow.rst.
#include "SensorSdfImport.h"
namespace XoviumSensors::Sdf
{
void FImport::SensorPlugins(FElement* S)
{
    bool HasFlow=false;
    for(auto* Plugin:Reader.Children(S,"plugin"))
    {
        FString Name,Filename;
        Reader.Attribute(Plugin,"name",Name,true);Reader.Attribute(Plugin,"filename",Filename,true);
        if(Name.TrimStartAndEnd().IsEmpty())Reader.Error(Plugin,TEXT("Sensor plugin name must not be empty."));
        if(Filename!=TEXT("libgazebo_opticalflow_plugin.so")&&Filename!=TEXT("gazebo_opticalflow_plugin"))
        {Reader.Error(Plugin,TEXT("Unsupported sensor plugin: ")+Filename);continue;}
        if(HasFlow){Reader.Error(Plugin,TEXT("Only one optical-flow plugin can own this camera's tracking history."));continue;}
        HasFlow=true;
        if(Config.Kind!=ESimSensorKind::Camera)
        {Reader.Error(Plugin,TEXT("Gazebo Classic optical flow requires a camera sensor."));continue;}
        Config.Kind=ESimSensorKind::OpticalFlow;
        Config.Sdf.Properties.Add(TEXT("plugin.classification"),TEXT("community-px4-extension"));
        Config.Sdf.Properties.Add(TEXT("optical_flow.plugin.name"),Name);
        Config.Sdf.Properties.Add(TEXT("optical_flow.plugin.filename"),Filename);
        int32 Rate=20;Int(Plugin,"outputRate",Rate);
        Config.Sdf.Properties.Add(TEXT("optical_flow.outputRate"),FString::FromInt(Rate));
        Config.OpticalFlow.OutputRateHz=Rate<=0?Config.UpdateRateHz:Rate;
        Bool(Plugin,"hasGyro",Config.OpticalFlow.bGyroEnabled);
        SaveText(Plugin,"robotNamespace",TEXT("optical_flow.robotNamespace"),TEXT("Gazebo namespace retained as metadata; native routing uses vehicle instance and sensor ID."));
        SaveText(Plugin,"gyroTopic",TEXT("optical_flow.gyroTopic"),TEXT("Gazebo gyroTopic is metadata, not a native sensor binding. Optical flow integrates ideal shared-state angular velocity when hasGyro is true."));
        if(Config.OpticalFlow.bGyroEnabled)
            Warn(Plugin,TEXT("Imported flow gyro uses ideal shared physics at image capture boundaries; a Gazebo IMU topic and its independent noise are not subscribed."));
        if(Rate<=0)Warn(Plugin,TEXT("Nonpositive Classic outputRate selects every fresh image; effective output rate equals capture rate."));
        Warn(Plugin,TEXT("PX4/Gazebo Classic extension: native image tracking uses independent instance state, simulation capture time, phased inclusive deadlines and a corrected zero-variance filter. PX4 routing is configured separately."));
    }
}
}
