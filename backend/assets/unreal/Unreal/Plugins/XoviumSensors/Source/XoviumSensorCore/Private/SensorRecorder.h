#pragma once
#include "SensorRecordingTypes.h"
#include "HAL/Runnable.h"
#include "Containers/Queue.h"
#include "UObject/StructOnScope.h"
class FRunnableThread;
class FEvent;
class FArchive;
struct FSensorRecordJob
{
    FString Event,Vehicle,Sensor,ClassPath,TypePath;
    int64 TimeUs=0,Sequence=0,Bytes=0;
    UScriptStruct* Type=nullptr;
    TUniquePtr<FStructOnScope> Value;
};
/** One game-thread producer and one owned background writer. No UObject access
 * from the worker: the immutable native UScriptStruct metadata is static. */
class FSensorRecorder final:public FRunnable
{
public:
    FSensorRecorder();
    ~FSensorRecorder();
    bool Start(const FSensorRecordingOptions& Options,FString& Error);
    bool Close();
    FSensorRecordingStatus Status() const;
    bool Accepts(const FGuid& Vehicle,const FString& Sensor) const;
    bool RecordsPhysics() const{return Options.bRecordPhysics;}
    void Record(const FString& Event,const FGuid& Vehicle,const FString& Sensor,int64 TimeUs,UScriptStruct* Type,const void* Value,const FString& ClassPath=FString());
    uint32 Run() override;
private:
    void Fail(const FString& Error);
    bool WriteRecord(TArray<uint8>& Payload);
    bool WriteSession(bool bFooter);
    FSensorRecordingOptions Options;
    FSensorRecordingStatus Current;
    FString EngineVersion,CreatedUtc;
    mutable FCriticalSection Mutex;
    bool bClosing=false;
    TQueue<FSensorRecordJob,EQueueMode::Spsc> Queue;
    TUniquePtr<FArchive> File;
    FRunnableThread* Thread=nullptr;
    FEvent* Wake=nullptr;
};
