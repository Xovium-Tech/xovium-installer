#pragma once
#include "CoreMinimal.h"
class UScriptStruct;
class FCborWriter;
namespace XoviumSensors::Recording
{
/** Reflected value encoding. No UObject references are dereferenced or saved.
 * Numeric bulk arrays use explicitly typed little-endian byte strings. */
bool EncodeStruct(FCborWriter& Writer,const UScriptStruct* Type,const void* Data,FString& Error);
int64 SnapshotBytes(const UScriptStruct* Type,const void* Data);
}
