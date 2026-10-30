#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Misc/Base64.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "OpticalFlow/OpticalFlowTracker.h"
#include <limits>
namespace
{
using namespace xovium::optical_flow;
TSharedPtr<FJsonObject> FlowReference()
{
    FString Text;TSharedPtr<FJsonObject> J;
    if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/px4-optical-flow-reference.json"))))
        FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);
    return J;
}
TArray<uint8> FlowPixels(const TSharedPtr<FJsonObject>& Frame)
{TArray<uint8> Pixels;FBase64::Decode(Frame->GetStringField(TEXT("mono8_base64")),Pixels);return Pixels;}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumFlowSource,"Xovium.Sensors.OpticalFlowActualSource",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumFlowSource::RunTest(const FString&)
{
    auto Reference=FlowReference();if(!TestTrue(TEXT("Pinned upstream estimator fixture exists"),Reference.IsValid()))return false;
    int32 Compared=0;
    for(const auto& Case:Reference->GetArrayField(TEXT("cases")))
    {
        auto C=Case->AsObject();const auto Name=C->GetStringField(TEXT("name"));Tracker T;Settings S;S.output_rate_hz=100;std::string Error;
        TestTrue(TEXT("Valid tracker configuration"),T.Configure(S,Error));double Worst=0;int32 QualityDelta=0,Valid=0;
        for(const auto& Frame:C->GetArrayField(TEXT("frames")))
        {
            auto F=Frame->AsObject();const auto Pixels=FlowPixels(F);const int64 Time=F->GetNumberField(TEXT("time_us"));Estimate M;
            const auto Result=T.Process(Pixels.GetData(),Pixels.Num(),Time,M,Error);
            if(Time==0){TestTrue(TEXT("First image initializes history without a measurement"),Result==Result::Warmup);continue;}
            TestTrue(Name+TEXT(" publishes on image boundary"),Result==Result::Published&&M.time_us==Time&&M.start_time_us==Time-10000&&M.frames==1);
            const int32 Quality=F->GetIntegerField(TEXT("quality"));
            if(M.quality>0)++Valid;
            if(Quality>0&&M.quality>0)Worst=FMath::Max(Worst,FMath::Max(FMath::Abs(M.angular_x_rad-F->GetNumberField(TEXT("x_rad"))),FMath::Abs(M.angular_y_rad-F->GetNumberField(TEXT("y_rad")))));
            QualityDelta=FMath::Max(QualityDelta,FMath::Abs(Quality-M.quality));++Compared;
            if(Name==TEXT("stationary"))TestTrue(TEXT("Textured zero-motion image keeps valid features"),M.quality==255&&M.angular_x_rad==0&&M.angular_y_rad==0&&Quality==0);
            if(Name==TEXT("blank")||Name==TEXT("lowcontrast"))TestTrue(TEXT("No fabricated flow without features"),M.quality==0&&M.angular_x_rad==0&&M.angular_y_rad==0);
        }
        AddInfo(FString::Printf(TEXT("Upstream %s: worst %.9g rad, maximum quality difference %d, valid %d/31"),*Name,Worst,QualityDelta,Valid));
        if(Name==TEXT("translation")||Name==TEXT("negative")||Name==TEXT("rotation")||Name==TEXT("affine"))
        {TestTrue(Name+TEXT(" source comparison within 0.00002 rad (0.005 pixel)"),Worst<.00002);TestTrue(Name+TEXT(" source accepted-feature quality differs at most one feature"),QualityDelta<=13);TestEqual(Name+TEXT(" all textured motion frames usable"),Valid,31);}
        if(Name==TEXT("occlusion"))
        {TestTrue(TEXT("Occlusion reacquisition remains within 0.04 pixel of source"),Worst<.00016);TestTrue(TEXT("Occlusion produces low quality then reacquires"),Valid>=20);}
    }
    TestEqual(TEXT("All 248 post-initialization reference frames compared"),Compared,248);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumFlowIsolation,"Xovium.Sensors.OpticalFlowIsolationTiming",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumFlowIsolation::RunTest(const FString&)
{
    auto Ref=FlowReference();if(!Ref)return false;
    const auto& Frames=Ref->GetArrayField(TEXT("cases"))[2]->AsObject()->GetArrayField(TEXT("frames"));
    Tracker A,B,Isolated;Settings S;S.output_rate_hz=20;std::string Error;
    TestTrue(TEXT("Three independent trackers configured"),A.Configure(S,Error)&&B.Configure(S,Error)&&Isolated.Configure(S,Error));
    TArray<Estimate> Expected;
    for(const auto& V:Frames){auto F=V->AsObject();auto P=FlowPixels(F);Estimate M;if(Isolated.Process(P.GetData(),P.Num(),F->GetNumberField(TEXT("time_us")),M,Error)==Result::Published)Expected.Add(M);}
    int32 Index=0;
    for(const auto& V:Frames)
    {
        auto F=V->AsObject();auto P=FlowPixels(F);Estimate M,N;int64 Time=F->GetNumberField(TEXT("time_us"));
        // A second vehicle uses a different image stream and a timestamp beyond
        // uint32 wrap. It must not affect the first tracker's images or rate.
        TArray<uint8> Blank;Blank.Init(127,P.Num());B.Process(Blank.GetData(),Blank.Num(),Time+5000000000LL,N,Error);
        const auto R=A.Process(P.GetData(),P.Num(),Time,M,Error);
        if(R==Result::Published)
        {
            TestTrue(TEXT("Interleaved vehicles equal isolated history"),Expected.IsValidIndex(Index)&&M.time_us==Expected[Index].time_us&&M.quality==Expected[Index].quality&&M.angular_x_rad==Expected[Index].angular_x_rad&&M.angular_y_rad==Expected[Index].angular_y_rad);
            TestEqual(TEXT("Inclusive 20Hz boundary, not upstream 16.67Hz at 100Hz capture"),M.time_us-M.start_time_us,int64(50000));++Index;
        }
    }
    TestEqual(TEXT("Six output intervals over 310ms"),Index,6);
    Tracker Slow;S.output_rate_hz=30;Slow.Configure(S,Error);int64 Last=-1;int32 SlowCount=0;
    const auto Pixels=FlowPixels(Frames[0]->AsObject());
    for(int32 I=0;I<40;++I)
    {
        Estimate M;const int64 Time=5000000000LL+I*10000;
        if(Slow.Process(Pixels.GetData(),Pixels.Num(),Time,M,Error)==Result::Published)
        {TestTrue(TEXT("Non-divisor rate keeps phase with at most one image-step quantization"),M.time_us-M.start_time_us==30000||M.time_us-M.start_time_us==40000);TestTrue(TEXT("64-bit capture clock preserved"),M.time_us>5000000000LL&&M.time_us>Last);Last=M.time_us;++SlowCount;}
    }
    TestEqual(TEXT("30Hz retains average rate over 390ms"),SlowCount,11);
    auto Bad=S;Bad.features=101;TestFalse(TEXT("Invalid edit rejected"),Slow.Configure(Bad,Error));
    Estimate M;TestTrue(TEXT("Rejected edit preserves valid configuration"),Slow.Process(Pixels.GetData(),Pixels.Num(),5390000000LL,M,Error)!=Result::Rejected); // later valid capture
    TestTrue(TEXT("Paused timestamp cannot create duplicate flow"),Slow.Process(Pixels.GetData(),Pixels.Num(),5390000000LL,M,Error)==Result::Rejected);
    TestTrue(TEXT("Partial image rejected"),Slow.Process(Pixels.GetData(),Pixels.Num()-1,5390000001LL,M,Error)==Result::Rejected);
    TestTrue(TEXT("Backwards time rejected"),Slow.Process(Pixels.GetData(),Pixels.Num(),1,M,Error)==Result::Rejected);
    Slow.Reset();TestTrue(TEXT("Explicit reset permits a new epoch"),Slow.Process(Pixels.GetData(),Pixels.Num(),0,M,Error)==Result::Warmup);
    Bad=S;Bad.focal_x=std::numeric_limits<float>::infinity();TestFalse(TEXT("Nonfinite focal length rejected"),Slow.Configure(Bad,Error));
    Bad=S;Bad.width=33;TestFalse(TEXT("Incomplete feature bins rejected"),Slow.Configure(Bad,Error));return true;
}
#endif
