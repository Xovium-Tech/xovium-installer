#include "LogicalCameraTypes.h"
bool FLogicalCameraConfiguration::Validate(double Near,double Far,double Fov,FString& Error) const
{
    Error.Reset();
    if(!FMath::IsFinite(Near)||!FMath::IsFinite(Far)||Near<0||Far<=Near||Far>1.e6)Error=TEXT("Logical camera requires 0 <= near < far <= 1,000,000 metres.");
    else if(!FMath::IsFinite(Fov)||Fov<.001||Fov>=UE_DOUBLE_PI||!FMath::IsFinite(AspectRatio)||AspectRatio<1.e-6||AspectRatio>1.e6)Error=TEXT("Logical camera FOV must be in [0.001,pi) radians and width/height aspect ratio in [1e-6,1e6].");
    else if(FrameId.Len()>256)Error=TEXT("Logical camera frame ID is limited to 256 characters.");
    return Error.IsEmpty();
}
bool FSensorModelPose::Validate() const
{return !ModelId.IsEmpty()&&ModelId.Len()<=256&&!Name.IsEmpty()&&Name.Len()<=256&&!PositionNedM.ContainsNaN()&&!OrientationFrdToNed.ContainsNaN()&&OrientationFrdToNed.IsNormalized();}
bool FLogicalCameraMeasurement::Validate() const
{
    FLogicalCameraConfiguration C;C.AspectRatio=AspectRatio;C.FrameId=FrameId;FString Error;
    if(TimeUs<0||PositionNedM.ContainsNaN()||SensorFrdToNed.ContainsNaN()||!SensorFrdToNed.IsNormalized()||!C.Validate(NearM,FarM,HorizontalFovRad,Error))return false;
    TSet<FString> Keys;
    for(const auto& D:Detections)
    {
        if(D.ModelId.IsEmpty()||D.ModelId.Len()>256||D.Name.IsEmpty()||D.Name.Len()>256||Keys.Contains(D.ModelId)||D.PositionFrdM.ContainsNaN()||D.ModelFrdToSensorFrd.ContainsNaN()||!D.ModelFrdToSensorFrd.IsNormalized())return false;
        Keys.Add(D.ModelId);
    }
    return true;
}
