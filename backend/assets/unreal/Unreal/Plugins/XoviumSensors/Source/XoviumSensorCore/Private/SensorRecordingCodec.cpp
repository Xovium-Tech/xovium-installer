#include "SensorRecordingCodec.h"
#include "CborWriter.h"
#include "UObject/UnrealType.h"
namespace XoviumSensors::Recording
{
namespace
{
void Container(FCborWriter& W,ECborCode Kind,int64 Count)
{
    // UE 5.6's writer leaves a finite zero-length container on its context
    // stack. An explicitly closed empty indefinite container is valid CBOR.
    W.WriteContainerStart(Kind,Count?Count:-1);if(!Count)W.WriteContainerEnd();
}
bool Include(const FProperty* P){return !CastField<FObjectPropertyBase>(P)&&!CastField<FInterfaceProperty>(P)&&!CastField<FDelegateProperty>(P)&&!CastField<FMulticastDelegateProperty>(P);}
bool Dynamic(const FProperty* P)
{
    if(CastField<FStrProperty>(P)||CastField<FTextProperty>(P)||CastField<FArrayProperty>(P)||CastField<FMapProperty>(P)||CastField<FSetProperty>(P))return true;
    if(const auto* S=CastField<FStructProperty>(P))for(TFieldIterator<FProperty> I(S->Struct);I;++I)if(Dynamic(*I))return true;
    return false;
}
int64 Extra(const FProperty* P,const void* V)
{
    if(const auto* S=CastField<FStrProperty>(P))return int64(S->GetPropertyValue(V).Len()+1)*sizeof(TCHAR)+64;
    if(CastField<FTextProperty>(P))return 1024; // No sensor payload currently uses localized FText.
    if(const auto* A=CastField<FArrayProperty>(P))
    {
        FScriptArrayHelper H(A,V);int64 Bytes=int64(H.Num())*A->Inner->ElementSize+64;
        if(Dynamic(A->Inner))for(int32 I=0;I<H.Num();++I)Bytes+=Extra(A->Inner,H.GetRawPtr(I));return Bytes;
    }
    if(const auto* M=CastField<FMapProperty>(P))
    {
        FScriptMapHelper H(M,V);int64 Bytes=int64(H.Num())*(M->KeyProp->ElementSize+M->ValueProp->ElementSize+64)+64;
        for(int32 I=0;I<H.GetMaxIndex();++I)if(H.IsValidIndex(I))Bytes+=Extra(M->KeyProp,H.GetKeyPtr(I))+Extra(M->ValueProp,H.GetValuePtr(I));return Bytes;
    }
    if(const auto* S=CastField<FStructProperty>(P))
    {int64 Bytes=0;for(TFieldIterator<FProperty> I(S->Struct);I;++I)if(Include(*I)&&Dynamic(*I))for(int32 N=0;N<I->ArrayDim;++N)Bytes+=Extra(*I,I->ContainerPtrToValuePtr<void>(V,N));return Bytes;}
    return 0;
}
FString PackedType(const FProperty* P)
{
    if(CastField<FEnumProperty>(P))return FString();
    if(const auto* B=CastField<FByteProperty>(P);B&&B->Enum)return FString();
    if(CastField<FDoubleProperty>(P))return TEXT("f64");if(CastField<FFloatProperty>(P))return TEXT("f32");
    if(CastField<FIntProperty>(P))return TEXT("i32");if(CastField<FUInt32Property>(P))return TEXT("u32");
    if(CastField<FInt64Property>(P))return TEXT("i64");if(CastField<FUInt64Property>(P))return TEXT("u64");
    if(CastField<FUInt16Property>(P))return TEXT("u16");if(CastField<FInt16Property>(P))return TEXT("i16");
    if(CastField<FInt8Property>(P))return TEXT("i8");
    if(const auto* S=CastField<FStructProperty>(P))
    {
        if(S->Struct==TBaseStructure<FVector>::Get()){static_assert(sizeof(FVector)==24);return TEXT("f64x3");}
        if(S->Struct==TBaseStructure<FQuat>::Get()){static_assert(sizeof(FQuat)==32);return TEXT("f64x4");}
    }
    return FString();
}
bool Value(FCborWriter& W,const FProperty* P,const void* V,FString& Error,int32 Depth);
bool Structure(FCborWriter& W,const UStruct* T,const void* Data,FString& Error,int32 Depth)
{
    if(Depth>64){Error=TEXT("Recording structure nesting exceeds 64.");W.WriteNull();return false;}
    int32 Count=0;for(TFieldIterator<FProperty> I(T);I;++I)if(Include(*I))++Count;
    bool Success=true;Container(W,ECborCode::Map,Count);
    for(TFieldIterator<FProperty> I(T);I;++I)if(Include(*I))
    {
        W.WriteValue(I->GetName());
        if(I->ArrayDim==1){Success=Value(W,*I,I->ContainerPtrToValuePtr<void>(Data),Error,Depth+1)&&Success;}
        else {W.WriteContainerStart(ECborCode::Array,I->ArrayDim);for(int32 N=0;N<I->ArrayDim;++N)Success=Value(W,*I,I->ContainerPtrToValuePtr<void>(Data,N),Error,Depth+1)&&Success;}
    }
    return Success;
}
bool Value(FCborWriter& W,const FProperty* P,const void* V,FString& Error,int32 Depth)
{
    if(Depth>64){Error=TEXT("Recording property nesting exceeds 64.");W.WriteNull();return false;}
    if(const auto* E=CastField<FEnumProperty>(P))W.WriteValue(E->GetEnum()->GetNameStringByValue(E->GetUnderlyingProperty()->GetSignedIntPropertyValue(V)));
    else if(const auto* B=CastField<FBoolProperty>(P))W.WriteValue(B->GetPropertyValue(V));
    else if(const auto* B=CastField<FByteProperty>(P);B&&B->Enum)W.WriteValue(B->Enum->GetNameStringByValue(B->GetPropertyValue(V)));
    else if(const auto* N=CastField<FNumericProperty>(P))
    {
        if(N->IsFloatingPoint()){if(CastField<FFloatProperty>(P))W.WriteValue(float(N->GetFloatingPointPropertyValue(V)));else W.WriteValue(N->GetFloatingPointPropertyValue(V));}
        else if(CastField<FUInt64Property>(P)||CastField<FUInt32Property>(P)||CastField<FUInt16Property>(P)||CastField<FByteProperty>(P))W.WriteValue(N->GetUnsignedIntPropertyValue(V));
        else W.WriteValue(N->GetSignedIntPropertyValue(V));
    }
    else if(const auto* S=CastField<FStrProperty>(P))W.WriteValue(S->GetPropertyValue(V));
    else if(const auto* N=CastField<FNameProperty>(P))W.WriteValue(N->GetPropertyValue(V).ToString());
    else if(const auto* S=CastField<FStructProperty>(P))return Structure(W,S->Struct,V,Error,Depth+1);
    else if(const auto* A=CastField<FArrayProperty>(P))
    {
        FScriptArrayHelper H(A,V);
        if(const auto* B=CastField<FByteProperty>(A->Inner);B&&!B->Enum)W.WriteValue(H.Num()?H.GetRawPtr():nullptr,uint64(H.Num()));
        else if(const FString Packed=PackedType(A->Inner);!Packed.IsEmpty())
        {
            // Unreal's supported Linux target is little endian. Array element
            // sizes above are fixed; no padding or UObject addresses enter data.
            static_assert(PLATFORM_LITTLE_ENDIAN);
            W.WriteContainerStart(ECborCode::Map,3);W.WriteValue(FString(TEXT("$array")));W.WriteValue(Packed+TEXT("-le"));W.WriteValue(FString(TEXT("count")));W.WriteValue(int64(H.Num()));W.WriteValue(FString(TEXT("data")));W.WriteValue(H.Num()?H.GetRawPtr():nullptr,uint64(H.Num())*A->Inner->ElementSize);
        }
        else {bool Success=true;Container(W,ECborCode::Array,H.Num());for(int32 I=0;I<H.Num();++I)Success=Value(W,A->Inner,H.GetRawPtr(I),Error,Depth+1)&&Success;return Success;}
    }
    else if(const auto* M=CastField<FMapProperty>(P))
    {
        FScriptMapHelper H(M,V);TArray<TPair<FString,int32>> Keys;
        for(int32 I=0;I<H.GetMaxIndex();++I)if(H.IsValidIndex(I))
        {
            FString Key;if(const auto* S=CastField<FStrProperty>(M->KeyProp))Key=S->GetPropertyValue(H.GetKeyPtr(I));
            else if(const auto* N=CastField<FNameProperty>(M->KeyProp))Key=N->GetPropertyValue(H.GetKeyPtr(I)).ToString();
            else {Error=TEXT("Recording map keys must be strings or names.");W.WriteNull();return false;}Keys.Emplace(Key,I);
        }
        Keys.Sort([](const auto& A,const auto& B){return A.Key<B.Key;});Container(W,ECborCode::Map,Keys.Num());
        bool Success=true;for(const auto& K:Keys){W.WriteValue(K.Key);Success=Value(W,M->ValueProp,H.GetValuePtr(K.Value),Error,Depth+1)&&Success;}return Success;
    }
    else {Error=TEXT("Unsupported recording property: ")+P->GetName()+TEXT(" (")+P->GetCPPType()+TEXT(")");W.WriteNull();return false;}
    return true;
}
}
bool EncodeStruct(FCborWriter& W,const UScriptStruct* T,const void* Data,FString& Error)
{return Structure(W,T,Data,Error,0);}
int64 SnapshotBytes(const UScriptStruct* T,const void* Data)
{
    int64 Bytes=T->GetStructureSize()+1024;
    for(TFieldIterator<FProperty> I(T);I;++I)if(Include(*I)&&Dynamic(*I))for(int32 N=0;N<I->ArrayDim;++N)Bytes+=Extra(*I,I->ContainerPtrToValuePtr<void>(Data,N));
    return Bytes;
}
}
