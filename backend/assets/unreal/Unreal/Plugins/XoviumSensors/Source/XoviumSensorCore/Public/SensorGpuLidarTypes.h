#pragma once
#include "CoreMinimal.h"
#include "SensorGpuLidarTypes.generated.h"

struct FSimSensorConfiguration;
class AActor;
class UPrimitiveComponent;
class FJsonObject;

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FGpuLidarConfiguration
{
    GENERATED_BODY()
    /** Zero selects Gazebo's automatic 128..1024 face resolution. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="GPU Lidar") int32 FaceSize=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="GPU Lidar") int64 VisibilityMask=4294967295LL;
    bool Validate(FString& Error) const;
    bool LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error);
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorLidarSurfaceConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="GPU Lidar") FString SourceId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="GPU Lidar") bool bEnabled=true;
    /** Authored Gazebo laser_retro; rendering clamps finite values to [0,2000]. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="GPU Lidar") double LaserRetro=0;
    /** Shared visual flags for rendered cameras and GPU LiDAR. Does not filter Chaos queries. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor Surface") int64 VisibilityMask=4294967295LL;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="GPU Lidar") TArray<FName> ComponentSelectors;
    bool Validate(FString& Error) const;
};
struct XOVIUMSENSORCORE_API FSensorLidarSurface
{
    FSensorLidarSurfaceConfiguration Configuration;
    TWeakObjectPtr<AActor> Actor;
    TArray<TWeakObjectPtr<UPrimitiveComponent>> Components;
};

/** One nearest-neighbour sample of a rendered 90-degree face. Directions are FRD. */
struct XOVIUMSENSORCORE_API FSensorGpuLidarTap
{
    int32 Face = 0;
    int32 Pixel = 0;
    /** Ogre face numbering, retained for reference comparisons only. */
    int32 SourceFace = 0;
    FVector2f UV = FVector2f::ZeroVector;
    FVector PixelDirectionFrd = FVector::ForwardVector;
    float AxialToRadial = 1;
};

/** Cached Gazebo/Ogre2 angular lookup. Uses the shared native face orientation:
 * forward, right, back, left, up, down. Does not query physics or render a scene.
 * Configure is transactional; renderers may keep the old lookup after rejection.
 */
class XOVIUMSENSORCORE_API FSensorGpuLidarLookup
{
public:
    bool Configure(const FSimSensorConfiguration& Configuration,FString& Error,int32 FaceSizeOverride=0);
    bool Matches(const FSimSensorConfiguration& Configuration,int32 FaceSizeOverride=0) const;
    int32 GetFaceSize() const {return FaceSize;}
    TConstArrayView<FSensorGpuLidarTap> GetTaps() const {return Taps;}
    bool NeedsFace(int32 Face) const {return Face>=0&&Face<6&&NeededFaces[Face];}
    /** Metres of camera-axis depth and authored laser_retro for each native face.
     * Unused faces may be empty; an empty retro face means all-zero reflectivity.
     * Geometry clipping must happen before this call. Background depth is +Inf.
     * Outputs are raw float scan channels, before measurement noise and Clamp.
     */
    bool Sample(const TConstArrayView<float> DepthFaces[6],const TConstArrayView<float> RetroFaces[6],
        double MinRangeM,double MaxRangeM,TArray<float>& Ranges,TArray<float>& Intensities,FString& Error) const;
private:
    int32 Horizontal=0,Vertical=0,Override=0,FaceSize=0;
    double HMin=0,HMax=0,VMin=0,VMax=0;
    bool NeededFaces[6]={false,false,false,false,false,false};
    TArray<FSensorGpuLidarTap> Taps;
};

namespace XoviumSensors
{
    /** R16_UNORM laser_retro buffer followed by the source shader's *2000. */
    XOVIUMSENSORCORE_API float EncodeGpuLidarRetro(double Retro);
    /** Lidar::Clamp after noise: NaN becomes maximum, infinities retain sign. */
    XOVIUMSENSORCORE_API double ClampGpuLidarRange(double Range,double MinRangeM,double MaxRangeM);
}
