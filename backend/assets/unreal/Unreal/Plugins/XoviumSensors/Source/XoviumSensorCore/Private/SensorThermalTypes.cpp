// Thermal encoding follows gz-rendering 10.0.2 thermal_camera_fs.glsl (OSRF 2019)
// and heat_signature_fs.glsl (OSRF 2021), Apache-2.0. See ThirdParty/NOTICE.
// UE changes: strict SI validation, optional higher precision, functional Kelvin noise.
#include "SensorThermalTypes.h"
#include <limits>
namespace
{
bool ValidFormat(ECameraPixelFormat F){return F==ECameraPixelFormat::Mono8||F==ECameraPixelFormat::Mono16;}
int32 MaximumCode(ECameraPixelFormat F){return F==ECameraPixelFormat::Mono8?255:65535;}
int32 RoundEven(float V)
{
    const int32 Lo=FMath::FloorToInt(V);const float Fraction=V-Lo;
    return Lo+(Fraction>.5f||(Fraction==.5f&&(Lo&1))?1:0);
}
}
bool FThermalCameraConfiguration::Validate(ECameraPixelFormat F,FString& Error) const
{
    Error.Reset();
    if(!ValidFormat(F))Error=TEXT("Thermal output requires Mono8 or Mono16 temperature codes.");
    else if(!FMath::IsFinite(AmbientTemperatureK)||AmbientTemperatureK<0||AmbientTemperatureK>1000000||!FMath::IsFinite(AmbientRangeK)||AmbientRangeK<0||AmbientRangeK>1000000)Error=TEXT("Thermal ambient temperature and range must be finite values in [0,1000000] kelvin.");
    else if(!FMath::IsFinite(MinTemperatureK)||!FMath::IsFinite(MaxTemperatureK)||MinTemperatureK<0||MaxTemperatureK<MinTemperatureK||MaxTemperatureK>1000000)Error=TEXT("Thermal temperature limits must be ordered in [0,1000000] kelvin.");
    else if(!FMath::IsFinite(LinearResolutionK)||LinearResolutionK<.000001||LinearResolutionK>1000)Error=TEXT("Thermal resolution must be in [0.000001,1000] kelvin per code.");
    else if(!FMath::IsFinite(NoiseStdDevK)||NoiseStdDevK<0||NoiseStdDevK>1000000||!FMath::IsFinite(BiasK)||FMath::Abs(BiasK)>1000000)Error=TEXT("Thermal noise/bias must be finite kelvin values; standard deviation must be nonnegative.");
    return Error.IsEmpty();
}
double FThermalCameraConfiguration::EffectiveResolution(ECameraPixelFormat F) const
{return F==ECameraPixelFormat::Mono8&&bGazeboL8ResolutionFallback&&LinearResolutionK<1?3.:double(float(LinearResolutionK));}
bool FThermalSurfaceConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(SourceId.IsEmpty()||SourceId.Len()>256)Error=TEXT("Thermal surface source ID must contain 1-256 characters.");
    else if(!FMath::IsFinite(TemperatureK)||TemperatureK<0||TemperatureK>1000000||!FMath::IsFinite(SignatureMinTemperatureK)||!FMath::IsFinite(SignatureMaxTemperatureK)||SignatureMinTemperatureK<0||SignatureMaxTemperatureK<SignatureMinTemperatureK||SignatureMaxTemperatureK>1000000)Error=TEXT("Thermal surface temperature and ordered signature limits must be finite kelvin values in [0,1000000].");
    else if(bUseHeatSignature&&!HeatSignature.IsValid())Error=TEXT("A heat signature requires a texture asset path.");
    return Error.IsEmpty();
}
bool FThermalMeasurement::Validate() const
{
    const int64 N=int64(Width)*Height;const int32 B=PixelFormat==ECameraPixelFormat::Mono8?1:2;
    return ValidFormat(PixelFormat)&&Width>0&&Height>0&&N<=8388608&&RowStrideBytes==int64(Width)*B&&Pixels.Num()==N*B&&TimeUs>=0&&DeliveryTimeUs>=0&&SkippedCaptures>=0&&FMath::IsFinite(LinearResolutionK)&&LinearResolutionK>=double(float(.000001))&&LinearResolutionK<=1000&&FMath::IsFinite(AmbientTemperatureK)&&AmbientTemperatureK>=0&&AmbientTemperatureK<=1000000&&Calibration.Effective.Validate()&&!CapturePositionNedM.ContainsNaN()&&!CaptureFrdToNed.ContainsNaN()&&CaptureFrdToNed.IsNormalized();
}
bool FThermalMeasurement::ReadTemperature(int32 X,int32 Y,double& K) const
{
    K=0;const int32 B=PixelFormat==ECameraPixelFormat::Mono8?1:2;
    if(!ValidFormat(PixelFormat)||X<0||Y<0||X>=Width||Y>=Height||int64(Width)*Height>8388608||RowStrideBytes!=int64(Width)*B||Pixels.Num()!=int64(RowStrideBytes)*Height||!FMath::IsFinite(LinearResolutionK)||LinearResolutionK<=0)return false;
    const int64 I=int64(Y)*RowStrideBytes+int64(X)*B;const int32 Code=Pixels[I]+(B==2?256*Pixels[I+1]:0);K=Code*LinearResolutionK;return true;
}
bool XoviumSensors::EncodeThermalPixel(const FThermalCameraConfiguration& C,ECameraPixelFormat F,double Ambient,bool Heat,double Surface,const FVector& Rgb,double Noise,int32& Code)
{
    FString Error;if(!C.Validate(F,Error)||!FMath::IsFinite(Ambient)||Ambient<0||Ambient>1000000||!FMath::IsFinite(Surface)||Surface<0||Surface>1000000||Rgb.ContainsNaN()||Rgb.GetMin()<0||Rgb.GetMax()>1||!FMath::IsFinite(Noise)||FMath::Abs(Noise)>1000000)return false;
    const float Resolution=C.EffectiveResolution(F);const int32 MaxCode=MaximumCode(F);float Temperature;
    if(Heat)
    {
        if(C.bGazeboHeatQuantization)
        {
            // The source material writes normalized heat into an RGBA8 intermediate.
            const float R=FMath::Clamp(float((Surface/double(Resolution))/MaxCode),0.f,1.f);const uint8 Byte=RoundEven(R*255.f);
            Temperature=(float(Byte)/255.f)*MaxCode*Resolution;
        }
        else Temperature=Surface;
    }
    else
    {
        // Background is unlit diffuse color, quantized by the same RGBA8 target.
        const float R=RoundEven(float(Rgb.X)*255.f)/255.f,G=RoundEven(float(Rgb.Y)*255.f)/255.f,B=RoundEven(float(Rgb.Z)*255.f)/255.f;
        const float Gray=R*.299f+G*.587f+B*.114f,Norm=1.f-Gray,Range=C.AmbientRangeK;
        Temperature=float(Ambient)-Range/2.f+(1.f-Norm)*Range;
    }
    Temperature=FMath::Clamp(Temperature,float(C.MinTemperatureK),float(C.MaxTemperatureK));
    // Noise is explicitly a native Kelvin extension, after source temperature clipping.
    Temperature+=float(C.BiasK+Noise);
    const float Normalized=FMath::Clamp((Temperature/Resolution)/float(MaxCode),0.f,1.f);
    Code=FMath::Clamp(RoundEven(Normalized*MaxCode),0,MaxCode);return true;
}
double XoviumSensors::HeatSignatureTemperature(const FThermalSurfaceConfiguration& S,double Red,ECameraPixelFormat F,double Resolution)
{
    if(!ValidFormat(F)||!FMath::IsFinite(Red)||!FMath::IsFinite(Resolution)||Resolution<=0)return std::numeric_limits<double>::quiet_NaN();
    const float Lo=FMath::Max(float(S.SignatureMinTemperatureK),0.f),Hi=FMath::Min(float(S.SignatureMaxTemperatureK),float(MaximumCode(F)*Resolution));
    return (Hi-Lo)*float(FMath::Clamp(Red,0.,1.))+Lo;
}
