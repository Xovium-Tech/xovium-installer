#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorThermalTypes.h"
#include "Misc/Paths.h"
#include "Misc/FileHelper.h"
#include "Serialization/JsonSerializer.h"
#include <limits>
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumThermalEncoding,"Xovium.Sensors.ThermalGazeboEncoding",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumThermalEncoding::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> Root;FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-thermal-reference.json")));FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Root);if(!TestTrue(TEXT("Actual thermal reference captured"),Root.IsValid()))return false;TestEqual(TEXT("Two formats and 26 scenarios"),Root->GetArrayField(TEXT("cases")).Num(),52);
    int32 Checked=0;
    for(const auto& Entry:Root->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const FString Mode=J->GetStringField(TEXT("mode")),Name=J->GetStringField(TEXT("format"))+TEXT("/")+Mode;const auto Format=J->GetStringField(TEXT("format"))==TEXT("L8")?ECameraPixelFormat::Mono8:ECameraPixelFormat::Mono16;
        // These cases isolate radiometric encoding from renderer geometry/UV mapping.
        if(!TArray<FString>{TEXT("uniform"),TEXT("no_range"),TEXT("ambient_colors"),TEXT("resolution"),TEXT("clamp"),TEXT("saturation"),TEXT("noise"),TEXT("noise_mean"),TEXT("default8"),TEXT("temperature_change"),TEXT("resolution_change"),TEXT("clamp_change"),TEXT("ambient_change"),TEXT("range_change")}.Contains(Mode))continue;
        int32 Index=0;
        for(const auto& Value:J->GetArrayField(TEXT("frames")))
        {
            const auto F=Value->AsObject();const auto First=J->GetArrayField(TEXT("frames"))[0]->AsObject();FThermalCameraConfiguration C;C.LinearResolutionK=F->GetNumberField(TEXT("resolution"));C.AmbientRangeK=First->GetNumberField(TEXT("range"));C.MinTemperatureK=F->GetNumberField(TEXT("min_temperature"));C.MaxTemperatureK=F->GetNumberField(TEXT("max_temperature"));const double Ambient=First->GetNumberField(TEXT("ambient"));
            const auto& Samples=F->GetArrayField(TEXT("samples"));const auto Obj=F->GetArrayField(TEXT("objects"))[1]->AsObject();int32 Code=-1;
            TestTrue(Name+TEXT(" authored/ambient sample accepted"),XoviumSensors::EncodeThermalPixel(C,Format,Ambient,Mode!=TEXT("ambient_colors"),Obj->GetNumberField(TEXT("temperature")),FVector(.2,.4,.6),0,Code));const int32 SourceCenter=Samples[24*64+32]->AsNumber();
            if(Format==ECameraPixelFormat::Mono8&&Mode==TEXT("ambient_colors")){TestEqual(TEXT("Recorded L8 source ambient-color code"),SourceCenter,98);TestEqual(TEXT("Explicit CPU nearest-even quantizer differs by one L8 code"),Code,99);}
            else TestEqual(Name+TEXT(" actual-source centre code"),Code,SourceCenter);
            TestTrue(Name+TEXT(" background sample accepted"),XoviumSensors::EncodeThermalPixel(C,Format,Ambient,false,0,FVector::ZeroVector,0,Code));const int32 SourceBackground=Samples[0]->AsNumber();
            if(Format==ECameraPixelFormat::Mono16&&Mode==TEXT("resolution_change")&&Index==1){TestEqual(TEXT("Recorded source half-code boundary"),SourceBackground,14707);TestEqual(TEXT("CPU nearest-even half-code boundary"),Code,14708);}
            else TestEqual(Name+TEXT(" actual-source background code"),Code,SourceBackground);
            if(Index==1&&(Mode==TEXT("ambient_change")||Mode==TEXT("range_change")))
            {
                C.AmbientRangeK=F->GetNumberField(TEXT("range"));XoviumSensors::EncodeThermalPixel(C,Format,F->GetNumberField(TEXT("ambient")),false,0,FVector::ZeroVector,0,Code);TestNotEqual(Name+TEXT(" native runtime edit corrects source stale uniform"),Code,int32(Samples[0]->AsNumber()));
            }
            TestEqual(Name+TEXT(" image/calibration timestamps match"),F->GetNumberField(TEXT("stamp_ns")),F->GetNumberField(TEXT("info_stamp_ns")));++Checked;++Index;
        }
    }
    TestEqual(TEXT("84 scalar source frames independently evaluated"),Checked,84);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumThermalValidation,"Xovium.Sensors.ThermalValidationAndUnits",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumThermalValidation::RunTest(const FString&)
{
    FThermalCameraConfiguration C;FString Error;int32 Code=17;TestFalse(TEXT("Thermal encoding cannot masquerade as RGB"),C.Validate(ECameraPixelFormat::Rgb8,Error));TestTrue(TEXT("L16 supported"),C.Validate(ECameraPixelFormat::Mono16,Error));TestEqual(TEXT("Pinned L8 low-resolution fallback"),C.EffectiveResolution(ECameraPixelFormat::Mono8),3.);C.bGazeboL8ResolutionFallback=false;TestTrue(TEXT("Native fine L8 resolution is explicit"),FMath::Abs(C.EffectiveResolution(ECameraPixelFormat::Mono8)-.01)<1.e-8);
    TestFalse(TEXT("Negative absolute temperature rejected"),XoviumSensors::EncodeThermalPixel(C,ECameraPixelFormat::Mono16,296,true,-1,FVector::ZeroVector,0,Code));TestEqual(TEXT("Invalid input does not partially overwrite output"),Code,17);
    C.bGazeboHeatQuantization=false;TestTrue(TEXT("Native precise temperature encoding"),XoviumSensors::EncodeThermalPixel(C,ECameraPixelFormat::Mono16,296,true,315.25,FVector::ZeroVector,0,Code));TestEqual(TEXT("Native precision avoids source RGBA8 intermediate"),Code,31525);C.BiasK=1;XoviumSensors::EncodeThermalPixel(C,ECameraPixelFormat::Mono16,296,true,315.25,FVector::ZeroVector,.25,Code);TestEqual(TEXT("Native bias and supplied noise are kelvin, not normalized image units"),Code,31650);
    C.LinearResolutionK=0;TestFalse(TEXT("Zero resolution rejected"),C.Validate(ECameraPixelFormat::Mono16,Error));C.LinearResolutionK=.01;C.MinTemperatureK=400;C.MaxTemperatureK=300;TestFalse(TEXT("Reversed thermal limits rejected"),C.Validate(ECameraPixelFormat::Mono16,Error));
    FThermalSurfaceConfiguration S;S.SourceId=TEXT("surface");S.bUseHeatSignature=true;TestFalse(TEXT("Missing heat texture diagnosed"),S.Validate(Error));S.HeatSignature=FSoftObjectPath(TEXT("/Game/Heat.Heat"));TestTrue(TEXT("Authored temperature field accepts texture path"),S.Validate(Error));TestEqual(TEXT("Red-channel physical range mapping"),XoviumSensors::HeatSignatureTemperature(S,.25,ECameraPixelFormat::Mono16,.01),275.);
    FThermalMeasurement M;M.Width=2;M.Height=1;M.RowStrideBytes=4;M.Pixels={0x4b,0x7b,0xff,0xff};M.Calibration.Effective.Fx=M.Calibration.Effective.Fy=1;double Temperature;TestTrue(TEXT("Little-endian complete thermal frame validates"),M.Validate());TestTrue(TEXT("Temperature code readable"),M.ReadTemperature(0,0,Temperature));TestEqual(TEXT("Read returns absolute kelvin"),Temperature,315.63);TestFalse(TEXT("Out-of-bounds pixel rejects"),M.ReadTemperature(2,0,Temperature));M.Pixels.Pop();TestFalse(TEXT("Truncated image rejects"),M.Validate());TestFalse(TEXT("Truncated read is safe"),M.ReadTemperature(0,0,Temperature));return true;
}
#endif
