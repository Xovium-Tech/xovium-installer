#pragma once
#include "CoreMinimal.h"
THIRD_PARTY_INCLUDES_START
#include <tinyxml2.h>
THIRD_PARTY_INCLUDES_END

namespace XoviumSensors::Sdf
{
struct FDiagnostic
{
    FString Path,Message;
    int32 Line=0;
};
/** Bounded XML reader shared by all sensor-specific SDF translators. Unknown
 * properties remain unconsumed and are reported by Finish, never silently lost. */
class FReader
{
public:
    using FElement=const tinyxml2::XMLElement;
    bool Parse(const FString& Xml);
    FElement* Root() const{return Document.RootElement();}
    FElement* Child(FElement* Parent,const ANSICHAR* Name,bool Required=false);
    TArray<FElement*> Children(FElement* Parent,const ANSICHAR* Name);
    bool Attribute(FElement* Element,const ANSICHAR* Name,FString& Value,bool Required=false);
    bool Text(FElement* Element,FString& Value);
    bool Number(FElement* Element,double& Value);
    bool Boolean(FElement* Element,bool& Value);
    bool Vector(FElement* Element,int32 Count,TArray<double>& Values);
    bool Finish();
    void Error(FElement* Element,const FString& Message,const FString& Suffix=FString());
    const TArray<FDiagnostic>& Diagnostics() const{return Issues;}
    static bool StrictNumber(const FString& Text,double& Value);
    FString Path(FElement* Element) const;
private:
    tinyxml2::XMLDocument Document;
    TArray<FDiagnostic> Issues;
    TSet<FElement*> Used;
    TSet<FElement*> ReadText;
    TMap<FElement*,TSet<FString>> UsedAttributes;
    bool Inspect(FElement* Element,int32 Depth,int32& Nodes);
    void CheckUnused(FElement* Element);
};
}
