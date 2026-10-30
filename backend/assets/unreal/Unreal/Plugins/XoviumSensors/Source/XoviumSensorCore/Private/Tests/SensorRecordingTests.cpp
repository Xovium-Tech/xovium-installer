#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorRecorder.h"
#include "SensorWorldSubsystem.h"
#include "SensorManagerComponent.h"
#include "ImuSensorComponent.h"
#include "StandardSensorComponents.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Serialization/JsonSerializer.h"
#include "UObject/UnrealType.h"
#include <limits>

namespace
{
FString Directory(){const auto P=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks/Recording"));IFileManager::Get().MakeDirectory(*P,true);return FPaths::ConvertRelativePathToFull(P);}
void Save(const FString& Name,const TSharedRef<FJsonObject>& Object)
{FString Text;FJsonSerializer::Serialize(Object,TJsonWriterFactory<>::Create(&Text));FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Directory(),Name));}
bool Included(const FProperty* P){return !CastField<FObjectPropertyBase>(P)&&!CastField<FInterfaceProperty>(P)&&!CastField<FDelegateProperty>(P)&&!CastField<FMulticastDelegateProperty>(P);}
bool Unsigned(const FProperty* P){return CastField<FByteProperty>(P)||CastField<FUInt16Property>(P)||CastField<FUInt32Property>(P)||CastField<FUInt64Property>(P);}
TSharedPtr<FJsonValue> Expected(const FProperty* P,const void* V);
TSharedRef<FJsonObject> ExpectedStruct(const UStruct* T,const void* Data)
{
    auto O=MakeShared<FJsonObject>();for(TFieldIterator<FProperty> I(T);I;++I)if(Included(*I))
    {
        if(I->ArrayDim==1)O->SetField(I->GetName(),Expected(*I,I->ContainerPtrToValuePtr<void>(Data)));
        else {TArray<TSharedPtr<FJsonValue>> A;for(int32 N=0;N<I->ArrayDim;++N)A.Add(Expected(*I,I->ContainerPtrToValuePtr<void>(Data,N)));O->SetArrayField(I->GetName(),A);}
    }
    return O;
}
TSharedPtr<FJsonValue> Expected(const FProperty* P,const void* V)
{
    if(auto* E=CastField<FEnumProperty>(P))return MakeShared<FJsonValueString>(E->GetEnum()->GetNameStringByValue(E->GetUnderlyingProperty()->GetSignedIntPropertyValue(V)));
    if(auto* B=CastField<FBoolProperty>(P))return MakeShared<FJsonValueBoolean>(B->GetPropertyValue(V));
    if(auto* B=CastField<FByteProperty>(P);B&&B->Enum)return MakeShared<FJsonValueString>(B->Enum->GetNameStringByValue(B->GetPropertyValue(V)));
    if(auto* N=CastField<FNumericProperty>(P))
    {
        if(N->IsInteger())
        {auto O=MakeShared<FJsonObject>();O->SetStringField(TEXT("$integer"),Unsigned(P)?FString::Printf(TEXT("%llu"),static_cast<unsigned long long>(N->GetUnsignedIntPropertyValue(V))):FString::Printf(TEXT("%lld"),static_cast<long long>(N->GetSignedIntPropertyValue(V))));return MakeShared<FJsonValueObject>(O);}
        const double D=N->GetFloatingPointPropertyValue(V);
        if(!FMath::IsFinite(D)||(D==0&&std::signbit(D)))
        {auto O=MakeShared<FJsonObject>();O->SetStringField(TEXT("$float"),FMath::IsNaN(D)?TEXT("nan"):D>0?TEXT("+inf"):D<0?TEXT("-inf"):TEXT("-0"));return MakeShared<FJsonValueObject>(O);}
        return MakeShared<FJsonValueNumber>(D);
    }
    if(auto* S=CastField<FStrProperty>(P))return MakeShared<FJsonValueString>(S->GetPropertyValue(V));
    if(auto* N=CastField<FNameProperty>(P))return MakeShared<FJsonValueString>(N->GetPropertyValue(V).ToString());
    if(auto* S=CastField<FStructProperty>(P))return MakeShared<FJsonValueObject>(ExpectedStruct(S->Struct,V));
    if(auto* A=CastField<FArrayProperty>(P)){FScriptArrayHelper H(A,V);TArray<TSharedPtr<FJsonValue>> Values;for(int32 I=0;I<H.Num();++I)Values.Add(Expected(A->Inner,H.GetRawPtr(I)));return MakeShared<FJsonValueArray>(Values);}
    if(auto* M=CastField<FMapProperty>(P))
    {FScriptMapHelper H(M,V);auto O=MakeShared<FJsonObject>();for(int32 I=0;I<H.GetMaxIndex();++I)if(H.IsValidIndex(I))O->SetField(Expected(M->KeyProp,H.GetKeyPtr(I))->AsString(),Expected(M->ValueProp,H.GetValuePtr(I)));return MakeShared<FJsonValueObject>(O);}
    checkNoEntry();return MakeShared<FJsonValueNull>();
}
void Fill(const FProperty* P,void* V,int32& Seed);
void FillStruct(UStruct* T,void* Data,int32& Seed)
{for(TFieldIterator<FProperty> I(T);I;++I)if(Included(*I))for(int32 N=0;N<I->ArrayDim;++N)Fill(*I,I->ContainerPtrToValuePtr<void>(Data,N),Seed);}
void Fill(const FProperty* P,void* V,int32& Seed)
{
    ++Seed;
    if(auto* E=CastField<FEnumProperty>(P))E->GetUnderlyingProperty()->SetIntPropertyValue(V,E->GetEnum()->GetValueByIndex(0));
    else if(auto* B=CastField<FBoolProperty>(P))B->SetPropertyValue(V,Seed%2!=0);
    else if(auto* B=CastField<FByteProperty>(P);B&&B->Enum)B->SetPropertyValue(V,uint8(B->Enum->GetValueByIndex(0)));
    else if(auto* N=CastField<FNumericProperty>(P))
    {
        if(N->IsFloatingPoint())N->SetFloatingPointPropertyValue(V,(Seed%2?-1:1)*(Seed+.125));
        else if(CastField<FUInt64Property>(P))N->SetIntPropertyValue(V,MAX_uint64-Seed);
        else if(CastField<FInt64Property>(P))N->SetIntPropertyValue(V,uint64(9007199254740993LL+Seed));
        else if(CastField<FUInt32Property>(P))N->SetIntPropertyValue(V,uint64(0xfedcba98u+Seed));
        else N->SetIntPropertyValue(V,Unsigned(P)?Seed%127:uint64(-Seed%127));
    }
    else if(auto* S=CastField<FStrProperty>(P))S->SetPropertyValue(V,FString::Printf(TEXT("żółć/センサー/%d"),Seed));
    else if(auto* N=CastField<FNameProperty>(P))N->SetPropertyValue(V,FName(*FString::Printf(TEXT("frame_%d"),Seed)));
    else if(auto* S=CastField<FStructProperty>(P))FillStruct(S->Struct,V,Seed);
    else if(auto* A=CastField<FArrayProperty>(P)){FScriptArrayHelper H(A,V);H.Resize(3);for(int32 I=0;I<3;++I)Fill(A->Inner,H.GetRawPtr(I),Seed);}
    else if(auto* M=CastField<FMapProperty>(P)){FScriptMapHelper H(M,V);H.EmptyValues();for(int32 I=0;I<2;++I){const int32 Index=H.AddDefaultValue_Invalid_NeedsRehash();Fill(M->KeyProp,H.GetKeyPtr(Index),Seed);Fill(M->ValueProp,H.GetValuePtr(Index),Seed);}H.Rehash();}
    else checkNoEntry();
}
struct FRecordingWorld
{
    UWorld* W;
    FRecordingWorld(){const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);}
    ~FRecordingWorld(){if(W)W->DestroyWorld(false);}
    USensorManagerComponent* Manager(){auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();return M;}
};
FSensorPhysicsState State(int64 T){FSensorPhysicsState S;S.TimeUs=T;return S;}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRecordingAllPayloads,"Xovium.Sensors.Recording.AllPayloads",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRecordingAllPayloads::RunTest(const FString&)
{
    FSensorRecorder R;FSensorRecordingOptions O;O.Directory=Directory();O.SessionName=TEXT("all-payloads");FString Error;
    if(!TestTrue(TEXT("Writer starts"),R.Start(O,Error)))return false;
    const TArray<UScriptStruct*> Types={FImuMeasurement::StaticStruct(),FGpsMeasurement::StaticStruct(),FBarometerMeasurement::StaticStruct(),FAltimeterMeasurement::StaticStruct(),FMagnetometerMeasurement::StaticStruct(),FAirspeedMeasurement::StaticStruct(),FLidarMeasurement::StaticStruct(),FImageMeasurement::StaticStruct(),FRgbdMeasurement::StaticStruct(),FDvlMeasurement::StaticStruct(),FForceTorqueMeasurement::StaticStruct(),FContactMeasurement::StaticStruct(),FOpticalTactileMeasurement::StaticStruct(),FSegmentationMeasurement::StaticStruct(),FBoundingBoxMeasurement::StaticStruct(),FOrganizedPointCloudMeasurement::StaticStruct(),FThermalMeasurement::StaticStruct(),FLogicalCameraMeasurement::StaticStruct(),FLogicalAudioMeasurement::StaticStruct(),FEnvironmentalMeasurement::StaticStruct(),FTouchMeasurement::StaticStruct(),FOpticalFlowMeasurement::StaticStruct(),FSimSensorConfiguration::StaticStruct(),FSensorPhysicsState::StaticStruct()};
    TArray<TSharedPtr<FJsonValue>> Cases;const FGuid Vehicle(1,2,3,4);int32 Seed=0;
    for(auto* T:Types)
    {
        FStructOnScope Value(T);FillStruct(T,Value.GetStructMemory(),Seed);
        if(T==FLidarMeasurement::StaticStruct())
        {auto* L=reinterpret_cast<FLidarMeasurement*>(Value.GetStructMemory());L->RangesM={0.,-0.,std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN(),1.e-200,1.e200};}
        if(T==FImageMeasurement::StaticStruct())
        {auto* I=reinterpret_cast<FImageMeasurement*>(Value.GetStructMemory());I->Pixels.SetNum(4096);for(int32 J=0;J<I->Pixels.Num();++J)I->Pixels[J]=uint8(J*37);}
        auto E=MakeShared<FJsonObject>();E->SetStringField(TEXT("type"),T->GetPathName());E->SetObjectField(TEXT("data"),ExpectedStruct(T,Value.GetStructMemory()));Cases.Add(MakeShared<FJsonValueObject>(E));
        R.Record(TEXT("measurement"),Vehicle,T->GetName(),9007199254740993LL,T,Value.GetStructMemory());
        // Destroy/overwrite the producer immediately: the worker must own its copy.
        Seed+=100;FillStruct(T,Value.GetStructMemory(),Seed);
    }
    TestTrue(TEXT("All snapshots drain and close"),R.Close());const auto S=R.Status();TestEqual(TEXT("Every populated payload written"),S.WrittenRecords,int64(Types.Num()));TestEqual(TEXT("No pending data after close"),S.PendingBytes,int64(0));TestEqual(TEXT("No lost data"),S.LostRecords,int64(0));
    auto Manifest=MakeShared<FJsonObject>();Manifest->SetStringField(TEXT("path"),S.Path);Manifest->SetArrayField(TEXT("expected"),Cases);Save(TEXT("all-payloads.json"),Manifest);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRecordingLifecycle,"Xovium.Sensors.Recording.Lifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRecordingLifecycle::RunTest(const FString&)
{
    FRecordingWorld W;auto* M=W.Manager();auto* Other=W.Manager();auto* Bus=W.W->GetSubsystem<USensorWorldSubsystem>();
    auto C=XoviumSensors::Defaults(ESimSensorKind::Imu);C.SensorId=TEXT("same-model-id");M->AddSensor(UImuSensorComponent::StaticClass(),C);Other->AddSensor(UImuSensorComponent::StaticClass(),C);
    M->SubmitPhysicsState(State(4000));Other->SubmitPhysicsState(State(4000));
    FSensorRecordingOptions O;O.Directory=Directory();O.SessionName=TEXT("lifecycle");O.bRecordPhysics=true;TestTrue(TEXT("World recording starts with existing configurations"),Bus->StartRecording(O));
    const FString Path=Bus->GetRecordingStatus().Path;TestFalse(TEXT("Second start cannot replace active recording"),Bus->StartRecording(O));TestEqual(TEXT("Active path retained"),Bus->GetRecordingStatus().Path,Path);
    TArray<TSharedPtr<FJsonValue>> ExpectedFrames;
    auto Subscription=Bus->OnNativeImuMeasurement.AddLambda([&](const FImuMeasurement& V){ExpectedFrames.Add(MakeShared<FJsonValueObject>(ExpectedStruct(FImuMeasurement::StaticStruct(),&V)));if(V.VehicleId==M->VehicleId&&V.TimeUs==28000)M->RemoveSensor(C.SensorId);});
    for(int64 T=8000;T<=32000;T+=4000)
    {
        if(T==12000)M->EnableSensor(C.SensorId,false);
        if(T==16000)M->EnableSensor(C.SensorId,true);
        if(T==20000){C.AccelBiasFrd=FVector(1,2,3);M->ConfigureSensor(C.SensorId,C);}
        if(T==24000)M->ResetSensor(C.SensorId);
        M->SubmitPhysicsState(State(T));Other->SubmitPhysicsState(State(T));
    }
    auto B=XoviumSensors::Defaults(ESimSensorKind::Barometer);B.SensorId=TEXT("runtime-created");M->AddSensor(UBarometerSensorComponent::StaticClass(),B);M->SubmitPhysicsState(State(36000));
    M->RemoveSensor(B.SensorId);M->SubmitPhysicsState(State(40000));
    Bus->OnNativeImuMeasurement.Remove(Subscription);TestTrue(TEXT("Stop drains on game thread"),Bus->StopRecording());TestEqual(TEXT("Clean state"),Bus->GetRecordingStatus().State,ESensorRecordingState::Complete);
    auto Manifest=MakeShared<FJsonObject>();Manifest->SetStringField(TEXT("path"),Path);Manifest->SetArrayField(TEXT("imu"),ExpectedFrames);Manifest->SetStringField(TEXT("vehicle"),M->VehicleId.ToString(EGuidFormats::DigitsWithHyphens));Manifest->SetStringField(TEXT("other"),Other->VehicleId.ToString(EGuidFormats::DigitsWithHyphens));Save(TEXT("lifecycle.json"),Manifest);
    // Same model ID routed by vehicle, case-sensitive sensor filter, no physics unless selected.
    O.SessionName=TEXT("filtered");O.VehicleIds={Other->VehicleId};O.SensorIds={C.SensorId};O.bRecordPhysics=false;TestTrue(TEXT("New session after stop"),Bus->StartRecording(O));const FString Filtered=Bus->GetRecordingStatus().Path;
    M->AddSensor(UImuSensorComponent::StaticClass(),C);M->SubmitPhysicsState(State(44000));Other->SubmitPhysicsState(State(44000));
    TestTrue(TEXT("Filtered close"),Bus->StopRecording());TestEqual(TEXT("Only selected vehicle initial + sample"),Bus->GetRecordingStatus().WrittenRecords,int64(2));
    Manifest=MakeShared<FJsonObject>();Manifest->SetStringField(TEXT("path"),Filtered);Manifest->SetStringField(TEXT("vehicle"),Other->VehicleId.ToString(EGuidFormats::DigitsWithHyphens));Save(TEXT("filtered.json"),Manifest);
    O.SessionName=TEXT("teardown");TestTrue(TEXT("Teardown session"),Bus->StartRecording(O));const FString Teardown=Bus->GetRecordingStatus().Path;Other->SubmitPhysicsState(State(48000));W.W->DestroyWorld(false);W.W=nullptr;
    Manifest=MakeShared<FJsonObject>();Manifest->SetStringField(TEXT("path"),Teardown);Save(TEXT("teardown.json"),Manifest);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRecordingLimits,"Xovium.Sensors.Recording.Limits",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRecordingLimits::RunTest(const FString&)
{
    FString Error;FSensorRecordingOptions O;O.Directory=Directory();O.SessionName=TEXT("../invalid");TestFalse(TEXT("Path escape name rejected"),O.Validate(Error));O.SessionName=TEXT("limits");O.MaxQueuedMiB=0;TestFalse(TEXT("Zero queue rejected"),O.Validate(Error));O.MaxQueuedMiB=16;
    FImageMeasurement Image;Image.Pixels.SetNumZeroed(2*1024*1024);const FGuid Vehicle(1,2,3,4);TArray<TSharedPtr<FJsonValue>> Cases;
    for(int32 Mode=0;Mode<3;++Mode)
    {
        FSensorRecorder R;O.MaxQueuedMiB=Mode==0?1:16;O.MaxRecordMiB=Mode==1?1:16;O.MaxFileMiB=Mode==2?1:16;
        TestTrue(TEXT("Limited writer starts"),R.Start(O,Error));R.Record(TEXT("measurement"),Vehicle,TEXT("image"),1,FImageMeasurement::StaticStruct(),&Image);
        TestFalse(TEXT("Limit breach fails explicitly"),R.Close());const auto S=R.Status();TestEqual(TEXT("Failed state"),S.State,ESensorRecordingState::Failed);TestFalse(TEXT("Actionable error"),S.Error.IsEmpty());TestEqual(TEXT("Queue drains after failure"),S.PendingBytes,int64(0));TestEqual(TEXT("Rejected or lost is counted"),S.RejectedRecords+S.LostRecords,int64(1));
        auto C=MakeShared<FJsonObject>();C->SetStringField(TEXT("path"),S.Path);C->SetNumberField(TEXT("mode"),Mode);C->SetStringField(TEXT("error"),S.Error);Cases.Add(MakeShared<FJsonValueObject>(C));
    }
    const FString Blocker=FPaths::Combine(Directory(),TEXT("regular-file"));FFileHelper::SaveStringToFile(TEXT("keep me"),*Blocker);O.Directory=Blocker;FSensorRecorder Bad;TestFalse(TEXT("Cannot use a regular file as directory"),Bad.Start(O,Error));FString Original;FFileHelper::LoadFileToString(Original,*Blocker);TestEqual(TEXT("Existing file preserved"),Original,FString(TEXT("keep me")));
    auto Manifest=MakeShared<FJsonObject>();Manifest->SetArrayField(TEXT("cases"),Cases);Save(TEXT("limits.json"),Manifest);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRecordingThroughput,"Xovium.Sensors.Recording.Throughput",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRecordingThroughput::RunTest(const FString&)
{
    FRecordingWorld W;TArray<USensorManagerComponent*> Vehicles;
    for(int32 I=0;I<4;++I)
    {
        auto* M=W.Manager();M->SetPhysicsRateHz(1000);Vehicles.Add(M);
        for(auto Kind:{ESimSensorKind::Imu,ESimSensorKind::Gps,ESimSensorKind::Magnetometer,ESimSensorKind::Barometer,ESimSensorKind::Altimeter,ESimSensorKind::Airspeed})
        {auto C=XoviumSensors::Defaults(Kind);C.SensorId=XoviumSensors::KindName(Kind);C.UpdateRateHz=1000;M->AddSensor(USensorManagerComponent::ClassForKind(Kind),C);}
        M->SubmitPhysicsState(State(1000));
    }
    auto* Bus=W.W->GetSubsystem<USensorWorldSubsystem>();FSensorRecordingOptions O;O.Directory=Directory();O.SessionName=TEXT("four-vehicle-1000hz");TestTrue(TEXT("Benchmark starts"),Bus->StartRecording(O));
    const double Start=FPlatformTime::Seconds();
    for(int64 T=2000;T<=1001000;T+=1000)for(auto* M:Vehicles){auto S=State(T);S.PhysicsStepSeconds=.001;S.VelocityNedMps=FVector(10,.5,0);S.PositionNedM=S.VelocityNedMps*(T/1.e6);M->SubmitPhysicsState(S);}
    const double ProducerSeconds=FPlatformTime::Seconds()-Start;TestTrue(TEXT("24,000 native samples drain without loss"),Bus->StopRecording());const double TotalSeconds=FPlatformTime::Seconds()-Start;const auto Status=Bus->GetRecordingStatus();TestEqual(TEXT("Initial configurations plus 4 x 6 x 1000 samples"),Status.WrittenRecords,int64(24024));
    auto Out=MakeShared<FJsonObject>();Out->SetStringField(TEXT("path"),Status.Path);Out->SetNumberField(TEXT("producer_seconds"),ProducerSeconds);Out->SetNumberField(TEXT("total_seconds"),TotalSeconds);Out->SetNumberField(TEXT("file_bytes"),Status.FileBytes);Out->SetNumberField(TEXT("peak_queue_bytes"),Status.PeakPendingBytes);Out->SetNumberField(TEXT("samples"),24000);Save(TEXT("throughput.json"),Out);
    AddInfo(FString::Printf(TEXT("Recording 4 vehicles / 24 sensors / 1000 Hz: producer %.3fs, drain %.3fs, %.2f MiB, queue peak %.2f MiB"),ProducerSeconds,TotalSeconds-ProducerSeconds,Status.FileBytes/(1024.*1024),Status.PeakPendingBytes/(1024.*1024)));return true;
}
#endif
