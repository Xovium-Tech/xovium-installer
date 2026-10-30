#pragma once
#include "SensorSdfReader.h"
#include "SensorSdfLibrary.h"
namespace XoviumSensors::Sdf
{
using FElement=FReader::FElement;
struct FImport
{
    FReader Reader;
    const FSensorSdfImportOptions& Options;
    FSimSensorConfiguration Config;
    TArray<FSensorSdfDiagnostic> Warnings;
    explicit FImport(const FSensorSdfImportOptions& In):Options(In){}
    void Warn(FElement* Element,const FString& Message);
    void Num(FElement* Parent,const char* Name,double& Out);
    void Int(FElement* Parent,const char* Name,int32& Out);
    void Bool(FElement* Parent,const char* Name,bool& Out);
    void Str(FElement* Parent,const char* Name,FString& Out);
    void SaveText(FElement* Parent,const char* Name,const FString& Key,const FString& Warning);
    void Noise(FElement* Element,FName Channel,double MeanSign=1);
    void Pose(FElement* Element,FVector& Position,FQuat& Rotation,FString& RelativeTo);
    void Mount(FElement* PoseElement);
    void Common(FElement* Sensor);
    void SensorPlugins(FElement* Sensor);
    void Inertial(FElement* Sensor);
    void Camera(FElement* Sensor);
    void Lidar(FElement* Sensor);
    void Dvl(FElement* Sensor);
    void Environmental(FElement* Sensor);
    void Plugin(FElement* Root,TArray<FSimSensorConfiguration>& Out);
};
}
