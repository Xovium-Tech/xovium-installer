#include "SensorRecorder.h"
#include "SensorRecordingCodec.h"
#include "CborWriter.h"
#include "HAL/RunnableThread.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "HAL/FileManager.h"
#include "Misc/ScopeLock.h"
#include "Misc/Paths.h"
#include "Misc/EngineVersion.h"
#include "Misc/DateTime.h"
#include "Misc/Crc.h"
#include "Serialization/Archive.h"
namespace
{
constexpr int64 MiB=1024*1024;
class FBoundedRecordingBuffer:public FArchive
{
public:
    TArray<uint8> Bytes;int64 Limit;
    explicit FBoundedRecordingBuffer(int64 Max):Limit(Max){SetIsSaving(true);}
    void Serialize(void* Data,int64 Size) override
    {
        if(IsError())return;
        if(Size<0||Size>Limit-Bytes.Num()){SetError();return;}
        if(Size)Bytes.Append(static_cast<const uint8*>(Data),int32(Size));
    }
    int64 Tell() override{return Bytes.Num();}
};
void Key(FCborWriter& W,const TCHAR* K){W.WriteValue(FString(K));}
}
bool FSensorRecordingOptions::Validate(FString& Error) const
{
    Error.Reset();
    if(Directory.Len()>4096||SessionName.IsEmpty()||SessionName.Len()>100||FPaths::MakeValidFileName(SessionName)!=SessionName||SessionName==TEXT(".")||SessionName==TEXT(".."))Error=TEXT("Choose a recording session name without path characters (1–100 characters).");
    else if(MaxQueuedMiB<1||MaxQueuedMiB>1024||MaxRecordMiB<1||MaxRecordMiB>1024||MaxFileMiB<1||MaxFileMiB>1048576)Error=TEXT("Recording queue and record limits allow 1–1024 MiB; file limit allows 1–1048576 MiB.");
    else if(VehicleIds.Num()>1024||SensorIds.Num()>4096)Error=TEXT("Recording filters exceed their vehicle/sensor limits.");
    for(const auto& Id:VehicleIds)if(!Id.IsValid())Error=TEXT("Recording vehicle filters require valid instance UUIDs.");
    for(const auto& Id:SensorIds)if(Id.IsEmpty()||Id.Len()>256)Error=TEXT("Recording sensor filters require 1–256 character IDs.");
    return Error.IsEmpty();
}
FSensorRecorder::FSensorRecorder(){Wake=FPlatformProcess::GetSynchEventFromPool(false);}
FSensorRecorder::~FSensorRecorder(){Close();FPlatformProcess::ReturnSynchEventToPool(Wake);}
FSensorRecordingStatus FSensorRecorder::Status() const {FScopeLock Lock(&Mutex);return Current;}
bool FSensorRecorder::Accepts(const FGuid& Vehicle,const FString& Sensor) const
{return (Options.VehicleIds.IsEmpty()||Options.VehicleIds.Contains(Vehicle))&&(Sensor.IsEmpty()||Options.SensorIds.IsEmpty()||Options.SensorIds.Contains(Sensor));}
bool FSensorRecorder::Start(const FSensorRecordingOptions& In,FString& Error)
{
    check(IsInGameThread());if(Thread||File){Error=TEXT("Recording is already open.");return false;}
    if(!In.Validate(Error))return false;Options=In;
    const FString Directory=FPaths::ConvertRelativePathToFull(In.Directory.IsEmpty()?FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorRecordings")):In.Directory);
    if(IFileManager::Get().FileExists(*Directory)||!IFileManager::Get().MakeDirectory(*Directory,true)){Error=TEXT("Cannot create recording directory: ")+Directory;return false;}
    Current.Path=FPaths::Combine(Directory,In.SessionName+TEXT("-")+FGuid::NewGuid().ToString(EGuidFormats::Digits)+TEXT(".xovrec"));
    File.Reset(IFileManager::Get().CreateFileWriter(*Current.Path,FILEWRITE_NoReplaceExisting|FILEWRITE_AllowRead));
    if(!File){Error=TEXT("Cannot create recording file: ")+Current.Path;Current.Error=Error;Current.State=ESensorRecordingState::Failed;return false;}
    const ANSICHAR Magic[]="XOVREC1\n";File->Serialize(const_cast<ANSICHAR*>(Magic),8);
    if(File->IsError()){Error=TEXT("Cannot write recording header.");File.Reset();Current.Error=Error;Current.State=ESensorRecordingState::Failed;return false;}
    Current.FileBytes=8;Current.State=ESensorRecordingState::Recording;EngineVersion=FEngineVersion::Current().ToString();CreatedUtc=FDateTime::UtcNow().ToIso8601();
    Thread=FRunnableThread::Create(this,TEXT("XoviumSensorRecorder"),0,TPri_BelowNormal);
    if(!Thread){Error=TEXT("Cannot start recording writer thread.");Fail(Error);File.Reset();return false;}
    return true;
}
void FSensorRecorder::Fail(const FString& Error)
{FScopeLock Lock(&Mutex);if(Current.Error.IsEmpty())Current.Error=Error;Current.State=ESensorRecordingState::Failed;bClosing=true;Wake->Trigger();}
void FSensorRecorder::Record(const FString& Event,const FGuid& Vehicle,const FString& Sensor,int64 Time,UScriptStruct* Type,const void* Value,const FString& ClassPath)
{
    check(IsInGameThread());if(!Accepts(Vehicle,Sensor))return;
    {FScopeLock Lock(&Mutex);if(bClosing||Current.State!=ESensorRecordingState::Recording)return;}
    const int64 Bytes=XoviumSensors::Recording::SnapshotBytes(Type,Value)+int64(Event.Len()+Sensor.Len()+ClassPath.Len()+128)*sizeof(TCHAR);
    FSensorRecordJob Job;
    {
        FScopeLock Lock(&Mutex);if(bClosing||Current.State!=ESensorRecordingState::Recording)return;
        if(Bytes>int64(Options.MaxQueuedMiB)*MiB-Current.PendingBytes)
        {++Current.RejectedRecords;Current.Error=TEXT("Recording queue is full. Recording stopped; no silent measurement drops. Increase the queue or reduce captured streams.");Current.State=ESensorRecordingState::Failed;bClosing=true;Wake->Trigger();return;}
        Current.PendingBytes+=Bytes;Current.PeakPendingBytes=FMath::Max(Current.PeakPendingBytes,Current.PendingBytes);Job.Sequence=++Current.AcceptedRecords;
    }
    Job.Event=Event;Job.Vehicle=Vehicle.ToString(EGuidFormats::DigitsWithHyphens);Job.Sensor=Sensor;Job.TimeUs=Time;Job.Type=Type;Job.TypePath=Type->GetPathName();Job.Bytes=Bytes;Job.ClassPath=ClassPath;
    Job.Value=MakeUnique<FStructOnScope>(Type);Type->CopyScriptStruct(Job.Value->GetStructMemory(),Value);
    Queue.Enqueue(MoveTemp(Job));Wake->Trigger();
}
bool FSensorRecorder::WriteRecord(TArray<uint8>& Payload)
{
    const uint32 Size=Payload.Num(),Crc=FCrc::MemCrc32(Payload.GetData(),Size);uint8 Header[8];
    for(int32 I=0;I<4;++I){Header[I]=uint8(Size>>(8*I));Header[4+I]=uint8(Crc>>(8*I));}
    {FScopeLock Lock(&Mutex);if(int64(Size)+8>Options.MaxFileMiB*MiB-Current.FileBytes){if(Current.Error.IsEmpty())Current.Error=TEXT("Recording file size limit reached.");Current.State=ESensorRecordingState::Failed;bClosing=true;return false;}}
    File->Serialize(Header,8);if(Size)File->Serialize(Payload.GetData(),Size);
    if(File->IsError()){Fail(TEXT("Recording write failed; storage may be unavailable or full."));return false;}
    {FScopeLock Lock(&Mutex);Current.FileBytes+=Size+8;}return true;
}
bool FSensorRecorder::WriteSession(bool bFooter)
{
    FBoundedRecordingBuffer Buffer(int64(Options.MaxRecordMiB)*MiB);FCborWriter W(&Buffer,ECborEndianness::StandardCompliant);const auto S=Status();
    W.WriteContainerStart(ECborCode::Map,8);
    Key(W,TEXT("event"));W.WriteValue(FString(bFooter?TEXT("session_end"):TEXT("session")));
    Key(W,TEXT("version"));W.WriteValue(int64(1));
    if(bFooter)
    {
        Key(W,TEXT("complete"));W.WriteValue(S.Error.IsEmpty()&&S.AcceptedRecords==S.WrittenRecords);
        Key(W,TEXT("error"));W.WriteValue(S.Error);Key(W,TEXT("accepted"));W.WriteValue(S.AcceptedRecords);Key(W,TEXT("written"));W.WriteValue(S.WrittenRecords);
        Key(W,TEXT("rejected"));W.WriteValue(S.RejectedRecords);Key(W,TEXT("lost"));W.WriteValue(S.LostRecords);
    }
    else
    {
        Key(W,TEXT("engine"));W.WriteValue(EngineVersion);Key(W,TEXT("created_utc"));W.WriteValue(CreatedUtc);
        Key(W,TEXT("coordinates"));W.WriteValue(FString(TEXT("SI; world NED; sensor FRD; mounts FLU radians. Fields retain explicit units and per-payload calibration.")));
        Key(W,TEXT("omitted"));W.WriteValue(FString(TEXT("UObject references (including render-target Texture). Immutable CPU measurement data is preserved.")));
        Key(W,TEXT("encoding"));W.WriteValue(FString(TEXT("Standard CBOR; $array descriptors contain explicit little-endian homogeneous arrays. Outer length/CRC32 are little endian.")));
        Key(W,TEXT("options"));FString Error;if(!XoviumSensors::Recording::EncodeStruct(W,FSensorRecordingOptions::StaticStruct(),&Options,Error)){Fail(Error);return false;}
    }
    if(Buffer.IsError()){Fail(TEXT("Recording session metadata exceeds the record limit."));return false;}return WriteRecord(Buffer.Bytes);
}
uint32 FSensorRecorder::Run()
{
    bool Writable=WriteSession(false);double LastFlush=FPlatformTime::Seconds();
    auto FlushIfDue=[&]()
    {
        if(FPlatformTime::Seconds()-LastFlush<.25)return;
        LastFlush=FPlatformTime::Seconds();if(File)File->Flush();
        if(File&&File->IsError()){Fail(TEXT("Recording flush failed."));Writable=false;}
    };
    for(;;)
    {
        FSensorRecordJob Job;
        while(Queue.Dequeue(Job))
        {
            bool Written=false;
            if(Writable)
            {
                FBoundedRecordingBuffer Buffer(int64(Options.MaxRecordMiB)*MiB);FCborWriter W(&Buffer,ECborEndianness::StandardCompliant);
                W.WriteContainerStart(ECborCode::Map,8);
                Key(W,TEXT("event"));W.WriteValue(Job.Event);Key(W,TEXT("sequence"));W.WriteValue(Job.Sequence);Key(W,TEXT("vehicle"));W.WriteValue(Job.Vehicle);
                Key(W,TEXT("sensor_id"));W.WriteValue(Job.Sensor);Key(W,TEXT("time_us"));W.WriteValue(Job.TimeUs);Key(W,TEXT("type"));W.WriteValue(Job.TypePath);
                Key(W,TEXT("class"));W.WriteValue(Job.ClassPath);Key(W,TEXT("data"));FString Error;
                if(!XoviumSensors::Recording::EncodeStruct(W,Job.Type,Job.Value->GetStructMemory(),Error))Fail(Error);
                else if(Buffer.IsError())Fail(TEXT("Encoded sensor record exceeds the configured record size limit."));
                else Written=WriteRecord(Buffer.Bytes);
                if(!Written)Writable=false;
            }
            {FScopeLock Lock(&Mutex);Current.PendingBytes-=Job.Bytes;if(Written)++Current.WrittenRecords;else ++Current.LostRecords;}
            Job=FSensorRecordJob();FlushIfDue();
        }
        {FScopeLock Lock(&Mutex);if(bClosing&&Current.PendingBytes==0)break;}
        FlushIfDue();Wake->Wait(250);
    }
    if(File&&!File->IsError())WriteSession(true);
    if(File){File->Flush();if(File->IsError())Fail(TEXT("Recording final flush failed."));File->Close();if(File->IsError())Fail(TEXT("Recording close failed."));File.Reset();}
    {FScopeLock Lock(&Mutex);Current.State=Current.Error.IsEmpty()?ESensorRecordingState::Complete:ESensorRecordingState::Failed;}
    return 0;
}
bool FSensorRecorder::Close()
{
    {FScopeLock Lock(&Mutex);bClosing=true;}Wake->Trigger();
    if(Thread){Thread->WaitForCompletion();delete Thread;Thread=nullptr;}
    if(File){File->Close();File.Reset();}
    return Status().Error.IsEmpty();
}
