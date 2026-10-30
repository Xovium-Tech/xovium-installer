#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorGpuLidarTypes.h"
#include "SensorTypes.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
#include <cmath>
#include <limits>
namespace
{
double Number(const TSharedPtr<FJsonValue>& V)
{
    if(V->Type==EJson::Number)return V->AsNumber();
    return V->AsString()==TEXT("nan")?std::numeric_limits<double>::quiet_NaN():V->AsString()==TEXT("-inf")?-std::numeric_limits<double>::infinity():std::numeric_limits<double>::infinity();
}
bool EqualNumber(double A,double B,double E)
{return std::isnan(B)?std::isnan(A):std::isinf(B)?A==B:FMath::IsFinite(A)&&FMath::Abs(A-B)<=E;}
FVector Vec(const TArray<TSharedPtr<FJsonValue>>& A){return FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());}
FQuat Quat(const TArray<TSharedPtr<FJsonValue>>& A){return FQuat(A[3]->AsNumber(),A[4]->AsNumber(),A[5]->AsNumber(),A[6]->AsNumber()).GetNormalized();}
TSharedPtr<FJsonObject> Reference()
{
    FString Text;TSharedPtr<FJsonObject> J;
    FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-gpu-lidar-reference.json")));
    FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);return J;
}
FSimSensorConfiguration Config(const TSharedPtr<FJsonObject>& J)
{
    auto C=XoviumSensors::Defaults(ESimSensorKind::Lidar);C.SensorId=TEXT("gpu-reference");C.UpdateRateHz=20;
    C.HorizontalSamples=J->GetIntegerField(TEXT("h"));C.VerticalSamples=J->GetIntegerField(TEXT("v"));
    C.HorizontalMinRad=J->GetNumberField(TEXT("hmin"));C.HorizontalMaxRad=J->GetNumberField(TEXT("hmax"));
    C.VerticalMinRad=J->GetNumberField(TEXT("vmin"));C.VerticalMaxRad=J->GetNumberField(TEXT("vmax"));
    C.MinRangeM=J->GetNumberField(TEXT("min"));C.MaxRangeM=J->GetNumberField(TEXT("max"));return C;
}
void Save(const TSharedPtr<FJsonObject>& J,const TCHAR* Name=TEXT("gpu-lidar-projection-comparison.json"))
{
    FString Text;FJsonSerializer::Serialize(J.ToSharedRef(),TJsonWriterFactory<>::Create(&Text));
    const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);
    FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,Name));
}
/** Independent analytic test-scene oracle. Production lookup contains no intersections.
 * Cases requiring partially clipped triangles are reserved for native GPU tests.
 */
double BoxRange(const FVector& Position,const FVector& Ray,const FSensorGpuLidarTap& Tap,
    const TSharedPtr<FJsonObject>& Frame,double Near,double Far,uint32 Mask,double& Retro)
{
    double Closest=std::numeric_limits<double>::infinity();Retro=0;
    for(const auto& Value:Frame->GetArrayField(TEXT("objects")))
    {
        const auto O=Value->AsObject();if(!O->GetBoolField(TEXT("visible"))||!(uint32(O->GetNumberField(TEXT("mask")))&Mask))continue;
        const auto& Pose=O->GetArrayField(TEXT("pose_ned"));const auto Q=Quat(Pose);
        const FVector Origin=Q.UnrotateVector(Position-Vec(Pose)),D=Q.UnrotateVector(Ray),Extent=Vec(O->GetArrayField(TEXT("size")))*.5;
        double Entry=-std::numeric_limits<double>::infinity(),Exit=std::numeric_limits<double>::infinity();bool Hit=true;
        for(int32 Axis=0;Axis<3;++Axis)
        {
            if(FMath::Abs(D[Axis])<1.e-15){Hit&=FMath::Abs(Origin[Axis])<=Extent[Axis];continue;}
            double A=(-Extent[Axis]-Origin[Axis])/D[Axis],B=(Extent[Axis]-Origin[Axis])/D[Axis];if(A>B)Swap(A,B);
            Entry=FMath::Max(Entry,A);Exit=FMath::Min(Exit,B);
        }
        if(!Hit||Entry<0||Entry>Exit)continue; // Source meshes cull the back-facing exit.
        const double Axial=Entry/Tap.AxialToRadial;
        if(Axial<Near/FMath::Sqrt(3.)||Axial>Far||Entry>=Closest)continue;
        Closest=Entry;Retro=O->GetNumberField(TEXT("retro"));
    }
    return Closest;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FGpuLidarProjectionReference,"Xovium.Sensors.GpuLidarProjectionGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FGpuLidarProjectionReference::RunTest(const FString&)
{
    const auto J=Reference();if(!TestTrue(TEXT("Actual Ogre2 scan/lookup fixture"),J.IsValid()))return false;
    int32 Cases=0,Taps=0,PixelDifferences=0,FaceDifferences=0;double MaxUV=0;TArray<TSharedPtr<FJsonValue>> Reports;
    for(const auto& Value:J->GetArrayField(TEXT("cases")))
    {
        const auto Case=Value->AsObject();const auto Name=Case->GetStringField(TEXT("mode"));const auto C=Config(Case);
        FSensorGpuLidarLookup Lookup;FString Error;if(!TestTrue(Name+TEXT(" configure"),Lookup.Configure(C,Error)))continue;
        TestEqual(TEXT("Pinned sensor version"),Case->GetStringField(TEXT("gz_sensors_version")),FString(TEXT("10.1.1")));
        const auto& UV=Case->GetArrayField(TEXT("cube_uv"));const auto& Sizes=Case->GetArrayField(TEXT("face_sizes"));
        TestEqual(Name+TEXT(" lookup dimensions"),Lookup.GetTaps().Num(),UV.Num());
        int32 Differences=0;double CaseUV=0;
        for(int32 I=0;I<Lookup.GetTaps().Num();++I)
        {
            const auto& Tap=Lookup.GetTaps()[I];const auto& Pixel=UV[I]->AsArray();const int32 SourceFace=Pixel[2]->AsNumber();const int32 N=Sizes[SourceFace]->AsNumber();
            TestEqual(Name+TEXT(" source face resolution"),Lookup.GetFaceSize(),N);
            const int32 X=FMath::FloorToInt(Pixel[0]->AsNumber()*N)%N,Y=FMath::FloorToInt(Pixel[1]->AsNumber()*N)%N;
            const double E=FMath::Max(FMath::Abs(double(Tap.UV.X)-Pixel[0]->AsNumber()),FMath::Abs(double(Tap.UV.Y)-Pixel[1]->AsNumber()));
            CaseUV=FMath::Max(CaseUV,E);if(Tap.SourceFace!=SourceFace)++FaceDifferences;
            if(Tap.SourceFace!=SourceFace||Tap.Pixel!=Y*N+X)++Differences;
            TestTrue(Name+TEXT(" normalized raster ray"),Tap.PixelDirectionFrd.IsUnit(1.e-12));++Taps;
        }
        MaxUV=FMath::Max(MaxUV,CaseUV);PixelDifferences+=Differences;++Cases;
        auto Row=MakeShared<FJsonObject>();Row->SetStringField(TEXT("case"),Name);Row->SetNumberField(TEXT("taps"),Lookup.GetTaps().Num());Row->SetNumberField(TEXT("face_size"),Lookup.GetFaceSize());Row->SetNumberField(TEXT("maximum_uv_error"),CaseUV);Row->SetNumberField(TEXT("pixel_differences"),Differences);Reports.Add(MakeShared<FJsonValueObject>(Row));
    }
    TestEqual(TEXT("All 41 source cases checked"),Cases,41);TestEqual(TEXT("Source face selection"),FaceDifferences,0);TestEqual(TEXT("Source nearest texel selection"),PixelDifferences,0);TestTrue(TEXT("RGBA32 lookup UV tolerance"),MaxUV<=1.2e-7);
    auto Evidence=MakeShared<FJsonObject>();Evidence->SetNumberField(TEXT("cases"),Cases);Evidence->SetNumberField(TEXT("taps"),Taps);Evidence->SetNumberField(TEXT("maximum_uv_error"),MaxUV);Evidence->SetNumberField(TEXT("pixel_differences"),PixelDifferences);Evidence->SetArrayField(TEXT("projection_cases"),Reports);Save(Evidence);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FGpuLidarDepthReference,"Xovium.Sensors.GpuLidarDepthGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FGpuLidarDepthReference::RunTest(const FString&)
{
    const auto J=Reference();if(!TestTrue(TEXT("Actual raw GPU frames"),J.IsValid()))return false;
    int32 Rays=0,WrongRanges=0,WrongRetro=0;double MaxRange=0,MaxRetro=0;
    for(const auto& Value:J->GetArrayField(TEXT("cases")))
    {
        const auto Case=Value->AsObject();const auto Name=Case->GetStringField(TEXT("mode"));
        // Partial vertex sphere clipping needs the actual mesh topology and a
        // native rendered test; the lookup itself is tested for all cases above.
        if(Name==TEXT("near_tilt"))continue;
        const auto C=Config(Case);FSensorGpuLidarLookup Lookup;FString Error;if(!Lookup.Configure(C,Error))continue;
        for(const auto& FrameValue:Case->GetArrayField(TEXT("frames")))
        {
            const auto Frame=FrameValue->AsObject();const auto& Pose=Frame->GetArrayField(TEXT("pose_ned"));const FVector Position=Vec(Pose);const FQuat Q=Quat(Pose);
            TArray<float> Depth[6],Retro[6];TConstArrayView<float> DepthViews[6],RetroViews[6];const int32 N=Lookup.GetFaceSize();
            for(int32 Face=0;Face<6;++Face)if(Lookup.NeedsFace(Face)){Depth[Face].Init(std::numeric_limits<float>::infinity(),N*N);Retro[Face].Init(0,N*N);}
            for(const auto& Tap:Lookup.GetTaps())
            {
                double Intensity;const double Range=BoxRange(Position,Q.RotateVector(Tap.PixelDirectionFrd),Tap,Frame,C.MinRangeM,C.MaxRangeM,uint32(Case->GetNumberField(TEXT("mask"))),Intensity);
                Depth[Tap.Face][Tap.Pixel]=Range/Tap.AxialToRadial;Retro[Tap.Face][Tap.Pixel]=Intensity;
            }
            for(int32 Face=0;Face<6;++Face){DepthViews[Face]=Depth[Face];RetroViews[Face]=Retro[Face];}
            TArray<float> Ranges,Intensities;if(!TestTrue(Name+TEXT(" native depth conversion"),Lookup.Sample(DepthViews,RetroViews,C.MinRangeM,C.MaxRangeM,Ranges,Intensities,Error)))continue;
            const auto& Expected=Frame->GetArrayField(TEXT("raw"));int32 CaseWrong=0;
            for(int32 I=0;I<Ranges.Num();++I)
            {
                const double E=Number(Expected[I*3]),R=Number(Expected[I*3+1]);
                // D32 projection followed by float reciprocal reconstruction:
                // |d range / d depth| grows as range^2 / near-plane. Allow two
                // float rounding units for raster/shader arithmetic, plus a
                // 20 micrometre floor for transformed vertices in these scenes.
                const double Tolerance=FMath::IsFinite(E)?FMath::Max(2.e-5,2*double(FLT_EPSILON)*E*E/(C.MinRangeM/FMath::Sqrt(3.))):0;
                if(!EqualNumber(Ranges[I],E,Tolerance)){++WrongRanges;++CaseWrong;}
                // Hardware R16_UNORM midpoint rounding may differ by one code.
                if(!EqualNumber(Intensities[I],R,2000./65535+.0001))++WrongRetro;
                if(FMath::IsFinite(Ranges[I])&&FMath::IsFinite(E))MaxRange=FMath::Max(MaxRange,FMath::Abs(Ranges[I]-E));
                MaxRetro=FMath::Max(MaxRetro,FMath::Abs(Intensities[I]-R));++Rays;
            }
            TestEqual(Name+TEXT(" analytic raster depth vs actual Ogre frame"),CaseWrong,0);
        }
    }
    TestTrue(TEXT("Thousands of actual GPU rays"),Rays>10000);TestEqual(TEXT("Range classification/metric tolerance"),WrongRanges,0);TestEqual(TEXT("R16_UNORM reflectivity"),WrongRetro,0);
    auto Evidence=MakeShared<FJsonObject>();Evidence->SetNumberField(TEXT("rays"),Rays);Evidence->SetNumberField(TEXT("range_failures"),WrongRanges);Evidence->SetNumberField(TEXT("retro_failures"),WrongRetro);Evidence->SetNumberField(TEXT("maximum_finite_range_error_m"),MaxRange);Evidence->SetNumberField(TEXT("maximum_retro_error"),MaxRetro);
    Evidence->SetStringField(TEXT("range_tolerance"),TEXT("max(20e-6 m, 2*FLT_EPSILON*range^2/(min_range/sqrt(3))); invalid classifications must match exactly"));
    Evidence->SetNumberField(TEXT("retro_tolerance"),2000./65535+.0001);Evidence->SetStringField(TEXT("scope"),TEXT("Analytic metric raster depths through native lookup vs actual Ogre2 frames; does not validate native scene capture. Partial near_tilt sphere clipping reserved for GPU capture tests."));
    Save(Evidence,TEXT("gpu-lidar-depth-comparison.json"));AddInfo(FString::Printf(TEXT("Compared %d rays; maximum finite depth error %.9g m, reflectivity %.9g."),Rays,MaxRange,MaxRetro));return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FGpuLidarLookupValidation,"Xovium.Sensors.GpuLidarLookupValidation",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FGpuLidarLookupValidation::RunTest(const FString&)
{
    auto C=XoviumSensors::Defaults(ESimSensorKind::Lidar);C.HorizontalSamples=C.VerticalSamples=1;C.HorizontalMinRad=C.HorizontalMaxRad=C.VerticalMinRad=C.VerticalMaxRad=0;
    FSensorGpuLidarLookup Lookup;FString Error;TestTrue(TEXT("Single ray prepared"),Lookup.Configure(C,Error));TestEqual(TEXT("Source minimum face size"),Lookup.GetFaceSize(),128);
    auto Invalid=C;Invalid.HorizontalSamples=0;TestFalse(TEXT("Empty pattern rejected"),Lookup.Configure(Invalid,Error));TestTrue(TEXT("Failed update preserves lookup"),Lookup.Matches(C));
    Invalid=C;Invalid.VerticalMaxRad=std::numeric_limits<double>::quiet_NaN();TestFalse(TEXT("Nonfinite angles rejected"),Lookup.Configure(Invalid,Error));
    TestFalse(TEXT("Invalid resource size rejected"),Lookup.Configure(C,Error,129));TestTrue(TEXT("Explicit face override"),Lookup.Configure(C,Error,256));
    TArray<float> Depth[6],Retro[6];TConstArrayView<float> D[6],R[6];TArray<float> Out={42},Intensity={7};const auto Tap=Lookup.GetTaps()[0];const int32 N=Lookup.GetFaceSize();
    TestFalse(TEXT("Missing face rejected"),Lookup.Sample(D,R,.1,10,Out,Intensity,Error));TestEqual(TEXT("Failed sample preserves ranges"),Out[0],42.f);TestEqual(TEXT("Failed sample preserves retro"),Intensity[0],7.f);
    Depth[Tap.Face].Init(5,N*N);Retro[Tap.Face].Init(123.456,N*N);D[Tap.Face]=Depth[Tap.Face];R[Tap.Face]=Retro[Tap.Face];
    TestTrue(TEXT("Rendered axial depth accepted"),Lookup.Sample(D,R,.1,10,Out,Intensity,Error));TestTrue(TEXT("Off-axis pixel radial range"),Out[0]>5);
    const float Before=Out[0];TestFalse(TEXT("Aliased output arrays rejected"),Lookup.Sample(D,R,.1,10,Out,Out,Error));TestEqual(TEXT("Alias failure preserves output"),Out[0],Before);
    TestTrue(TEXT("Actual retro quantization"),FMath::Abs(Intensity[0]-123.44548797607422)<.0001);
    Retro[Tap.Face][Tap.Pixel]=std::numeric_limits<float>::quiet_NaN();TestFalse(TEXT("Nonfinite reflectivity rejected"),Lookup.Sample(D,R,.1,10,Out,Intensity,Error));
    TestFalse(TEXT("Zero projection near rejected"),Lookup.Sample(D,R,0,10,Out,Intensity,Error));
    const double Inf=std::numeric_limits<double>::infinity();
    TestEqual(TEXT("NaN source clamp"),XoviumSensors::ClampGpuLidarRange(std::numeric_limits<double>::quiet_NaN(),.1,10),10.);
    TestTrue(TEXT("Positive infinity preserved"),XoviumSensors::ClampGpuLidarRange(Inf,.1,10)==Inf);TestTrue(TEXT("Negative infinity preserved"),XoviumSensors::ClampGpuLidarRange(-Inf,.1,10)==-Inf);
    TestEqual(TEXT("Finite noisy range clamped"),XoviumSensors::ClampGpuLidarRange(-5,.1,10),.1);return true;
}
#endif
