#include "SensorManagerComponent.h"
#include "SimSensorComponent.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"

bool USensorManagerComponent::ImportSdfSensors(const TArray<FString>& Definitions,const FSensorSdfImportOptions& Options,bool bReplaceExisting,TArray<FString>& SensorIds,TArray<FSensorSdfDiagnostic>& Diagnostics)
{
    check(IsInGameThread());Diagnostics.Reset();SensorIds.Reset();
    auto Fail=[&](const FString& Error)
    {FSensorSdfDiagnostic D;D.Path=TEXT("/import");D.Message=Error;Diagnostics.Add(MoveTemp(D));return Reject(Error);};
    if(bShuttingDown||Definitions.IsEmpty()||Definitions.Num()>128)return Fail(TEXT("Import requires 1–128 standalone sensor or plugin definitions and a running manager."));
    if(bReplaceExisting&&HasPendingChanges())return Fail(TEXT("Wait for queued physics-step changes before replacing sensors from SDF."));
    int64 Total=0;for(const auto& Xml:Definitions)Total+=Xml.Len();if(Total>8*1024*1024)return Fail(TEXT("Combined SDF definitions exceed 8 Mi-characters."));
    FSensorSdfImportOptions Context=Options;Context.PhysicsRateHz=GetPhysicsRateHz();
    TArray<FPendingSensorCommand> Validated;TArray<FString> Ids;TSet<FString> Unique=bReplaceExisting?TSet<FString>():ReservedIds;
    if(bReplaceExisting){FPendingSensorCommand Clear;Clear.Operation=4;Validated.Add(Clear);}
    for(int32 Index=0;Index<Definitions.Num();++Index)
    {
        TArray<FSimSensorConfiguration> Configurations;TArray<FSensorSdfDiagnostic> Issues;
        const bool Parsed=USensorSdfLibrary::ParseDefinitions(Definitions[Index],Context,Configurations,Issues);
        for(auto& D:Issues){D.Path=FString::Printf(TEXT("/definitions[%d]"),Index)+D.Path;Diagnostics.Add(MoveTemp(D));}
        if(!Parsed)return Reject(TEXT("SDF validation failed; no sensors were queued."));
        if(Ids.Num()+Configurations.Num()>128)return Fail(TEXT("One import may create at most 128 sensors."));
        for(auto& Configuration:Configurations)
        {
        FPendingSensorCommand Command;Command.Config=MoveTemp(Configuration);
        FString Error;if(!ValidateConfiguration(Command.Config,Error))return Fail(Error);
        if(Unique.Contains(Command.Config.SensorId))return Fail(TEXT("Duplicate sensor ID: ")+Command.Config.SensorId);
        Command.SensorClass=ClassForKind(Command.Config.Kind);
        if(!Command.SensorClass||Command.SensorClass->HasAnyClassFlags(CLASS_Abstract)||!Command.SensorClass->GetDefaultObject<USimSensorComponent>()->SupportsKind(Command.Config.Kind))
            return Fail(TEXT("Sensor class is unavailable for this SDF type."));
        if(!Command.SensorClass->GetDefaultObject<USimSensorComponent>()->PrepareConfiguration(Command.Config,Command.Resources,Error))return Fail(Error);
        Unique.Add(Command.Config.SensorId);Ids.Add(Command.Config.SensorId);Validated.Add(MoveTemp(Command));
        }
    }
    // Preparation above cannot publish or register sensors. Commit only after the
    // entire batch passes, including class/resource checks and existing-ID checks.
    if(bReplaceExisting)for(const auto& S:Sensors)if(IsValid(S))PendingRemoval.Add(S->Configuration.SensorId);
    Pending.Append(MoveTemp(Validated));ReservedIds=MoveTemp(Unique);SensorIds=MoveTemp(Ids);LastError.Reset();return true;
}
bool USensorManagerComponent::ImportSdfDefinitionsFile(const FString& Path,const FSensorSdfImportOptions& Options,TArray<FString>& SensorIds,TArray<FSensorSdfDiagnostic>& Diagnostics)
{
    check(IsInGameThread());SensorIds.Reset();Diagnostics.Reset();FString Xml;const int64 Size=IFileManager::Get().FileSize(*Path);
    if(Size<0||Size>32*1024*1024||!FFileHelper::LoadFileToString(Xml,*Path))
    {FSensorSdfDiagnostic D;D.Path=Path;D.Message=TEXT("Cannot read SDF file, or file exceeds 32 MiB.");Diagnostics.Add(D);return Reject(D.Message);}
    return ImportSdfSensors({Xml},Options,false,SensorIds,Diagnostics);
}
bool USensorManagerComponent::ImportSdfFile(const FString& Path,const FSensorSdfImportOptions& Options,FString& SensorId,TArray<FSensorSdfDiagnostic>& Diagnostics)
{
    SensorId.Reset();TArray<FString> Ids;
    if(!ImportSdfDefinitionsFile(Path,Options,Ids,Diagnostics))return false;
    SensorId=Ids[0];return true;
}
