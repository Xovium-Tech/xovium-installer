#pragma once
#include "CoreMinimal.h"
class FJsonObject;

namespace XoviumSensors
{
/** Canonical property names without unknown fields, enum numbers or primitive type coercion. */
XOVIUMSENSORCORE_API bool CanonicalSensorStructJson(const TSharedPtr<FJsonObject>& Input,const UStruct* Type,TSharedPtr<FJsonObject>& Output);
/** Reject repeated object keys before UE's case-insensitive map can overwrite
 * them. Profiles and controls must validate the complete authored input.
 */
XOVIUMSENSORCORE_API bool ParseUniqueJsonObject(const FString& Text,TSharedPtr<FJsonObject>& Out);
}
