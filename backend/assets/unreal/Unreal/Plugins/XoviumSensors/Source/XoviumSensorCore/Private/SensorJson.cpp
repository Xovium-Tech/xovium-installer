#include "SensorJson.h"
#include "UObject/UnrealType.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

namespace
{
bool ValidNumber(const TSharedPtr<FJsonValue>& Value,const FNumericProperty* Property)
{
    if(!Value||Value->Type!=EJson::Number||!FMath::IsFinite(Value->AsNumber()))return false;
    const double Number=Value->AsNumber();
    if(!Property->IsInteger())return true;
    // JSON numbers are doubles. Restrict integer input to exact safe values,
    // then ask the reflected destination type to enforce its actual range.
    // This permits uint32 masks stored in int64 without widening int32 fields.
    return FMath::Abs(Number)<=9007199254740991.&&FMath::FloorToDouble(Number)==Number
        &&Property->CanHoldValue(static_cast<int64>(Number));
}
}

bool XoviumSensors::ParseUniqueJsonObject(const FString& Text,TSharedPtr<FJsonObject>& Out)
{
    struct FContainer {bool bObject;TSet<FName> Keys;};
    TArray<FContainer> Stack;
    const auto Reader=TJsonReaderFactory<>::Create(Text);EJsonNotation Token;
    while(Reader->ReadNext(Token))
    {
        if(Token==EJsonNotation::Error)return false;
        const bool End=Token==EJsonNotation::ObjectEnd||Token==EJsonNotation::ArrayEnd;
        if(!End&&!Stack.IsEmpty()&&Stack.Last().bObject)
        {
            const FName Key(*Reader->GetIdentifier());
            if(Stack.Last().Keys.Contains(Key))return false;
            Stack.Last().Keys.Add(Key);
        }
        if(Token==EJsonNotation::ObjectStart||Token==EJsonNotation::ArrayStart)Stack.Add({Token==EJsonNotation::ObjectStart,{}});
        else if(End)
        {
            if(Stack.IsEmpty())return false;
            Stack.Pop();
        }
    }
    TSharedPtr<FJsonObject> Parsed;
    if(!Stack.IsEmpty()||!Reader->GetErrorMessage().IsEmpty()||!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Parsed)||!Parsed)return false;
    Out=MoveTemp(Parsed);return true;
}

// Shared strict property validation for runtime controls and saved profiles.
bool XoviumSensors::CanonicalSensorStructJson(const TSharedPtr<FJsonObject>& Input, const UStruct* Type, TSharedPtr<FJsonObject>& Output)
{
    if(!Input)return false;
    Output = MakeShared<FJsonObject>();
    for (const auto& Field : Input->Values)
    {
        auto* P = FindFProperty<FProperty>(Type,FName(*Field.Key));
        if (!P || !Field.Value || Field.Value->IsNull() || Output->HasField(P->GetName())) return false;
        auto Value = Field.Value;
        if (auto* Enum = CastField<FEnumProperty>(P))
        {
            FString Name;
            if (Value->Type != EJson::String || !Value->TryGetString(Name) || Enum->GetEnum()->GetValueByNameString(Name) == INDEX_NONE) return false;
        }
        else if (CastField<FBoolProperty>(P)) { if (Value->Type != EJson::Boolean) return false; }
        else if (auto* Number = CastField<FNumericProperty>(P))
        {
            if(!ValidNumber(Value,Number))return false;
        }
        else if (CastField<FStrProperty>(P)||CastField<FNameProperty>(P)) { if (Value->Type != EJson::String) return false; }
        else if (auto* Struct = CastField<FStructProperty>(P))
        {
            const TSharedPtr<FJsonObject>* Item; TSharedPtr<FJsonObject> Canonical;
            if (!Value->TryGetObject(Item) || !XoviumSensors::CanonicalSensorStructJson(*Item,Struct->Struct,Canonical)) return false;
            Value = MakeShared<FJsonValueObject>(Canonical);
        }
        else if (auto* Array = CastField<FArrayProperty>(P))
        {
            const TArray<TSharedPtr<FJsonValue>>* Items; auto* Inner = CastField<FStructProperty>(Array->Inner);
            const bool Strings=CastField<FStrProperty>(Array->Inner)!=nullptr;const auto* Numeric=CastField<FNumericProperty>(Array->Inner);
            if ((!Inner&&!Strings&&!Numeric) || !Value->TryGetArray(Items)) return false;
            TArray<TSharedPtr<FJsonValue>> CanonicalItems;
            for (const auto& Item : *Items)
            {
                if(!Item)return false;
                if(Strings){if(Item->Type!=EJson::String)return false;CanonicalItems.Add(Item);continue;}
                if(Numeric){if(!ValidNumber(Item,Numeric))return false;CanonicalItems.Add(Item);continue;}
                const TSharedPtr<FJsonObject>* Object; TSharedPtr<FJsonObject> Canonical;
                if (!Item->TryGetObject(Object) || !XoviumSensors::CanonicalSensorStructJson(*Object,Inner->Struct,Canonical)) return false;
                CanonicalItems.Add(MakeShared<FJsonValueObject>(Canonical));
            }
            Value = MakeShared<FJsonValueArray>(CanonicalItems);
        }
        else return false;
        Output->SetField(P->GetName(),Value);
    }
    return true;
}
