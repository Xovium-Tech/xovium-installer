#include "SensorSdfReader.h"

namespace XoviumSensors::Sdf
{
FString FReader::Path(FElement* Element) const
{
    FString Result;
    for(auto* Node=Element;Node;Node=Node->Parent()?Node->Parent()->ToElement():nullptr)
    {
        FString Part=FString(UTF8_TO_TCHAR(Node->Name())).Left(256);
        if(const char* Name=Node->Attribute("name"))Part+=TEXT("[@name='")+FString(UTF8_TO_TCHAR(Name)).Left(256)+TEXT("']");
        Result=TEXT("/")+Part+Result;
    }
    return Result.IsEmpty()?TEXT("/"):Result;
}
void FReader::Error(FElement* Element,const FString& Message,const FString& Suffix)
{
    if(Issues.Num()<256)Issues.Add({Path(Element)+Suffix,Message,Element?Element->GetLineNum():0});
}
bool FReader::Parse(const FString& Xml)
{
    Document.Clear();Issues.Reset();Used.Reset();ReadText.Reset();UsedAttributes.Reset();
    if(Xml.Len()>8*1024*1024){Error(nullptr,TEXT("SDF XML exceeds the 8 Mi-character limit."));return false;}
    const FTCHARToUTF8 Utf8(*Xml);
    if(Document.Parse(Utf8.Get(),Utf8.Length())!=tinyxml2::XML_SUCCESS)
    {Issues.Add({TEXT("/"),FString(UTF8_TO_TCHAR(Document.ErrorStr())),Document.ErrorLineNum()});return false;}
    int32 Roots=0,Nodes=0;
    for(auto* Node=Document.FirstChild();Node;Node=Node->NextSibling())
    {
        if(auto* Element=Node->ToElement()){++Roots;Inspect(Element,0,Nodes);}
        else if(!Node->ToComment()&&!Node->ToDeclaration())Error(nullptr,TEXT("Unsupported XML document node; DTDs and custom entities are not supported."));
    }
    if(Roots!=1)Error(nullptr,TEXT("Expected exactly one XML root element."));
    if(Root())Used.Add(Root());
    return Issues.IsEmpty();
}
bool FReader::Inspect(FElement* Element,int32 Depth,int32& Nodes)
{
    if(++Nodes>65536||Depth>64){Error(Element,TEXT("SDF exceeds the 65,536-element or 64-level limit."));return false;}
    if(FCStringAnsi::Strlen(Element->Name())>256){Error(Element,TEXT("XML element name exceeds 256 UTF-8 bytes."));return false;}
    int32 Attributes=0;for(auto* A=Element->FirstAttribute();A;A=A->Next())++Attributes;
    if(Attributes>128)Error(Element,TEXT("An SDF element may have at most 128 attributes."));
    bool HasText=false,HasElements=false;
    for(auto* Node=Element->FirstChild();Node;Node=Node->NextSibling())
    {
        if(auto* Child=Node->ToElement())
        {HasElements=true;if(!Inspect(Child,Depth+1,Nodes))return false;}
        else if(auto* Value=Node->ToText())HasText|=!FString(UTF8_TO_TCHAR(Value->Value())).TrimStartAndEnd().IsEmpty();
        else if(!Node->ToComment())Error(Element,TEXT("Unsupported XML node inside an SDF element."));
    }
    if(HasText&&HasElements)Error(Element,TEXT("Mixed element/text content is not supported by the sensor schema."));
    return Issues.IsEmpty();
}
FReader::FElement* FReader::Child(FElement* Parent,const ANSICHAR* Name,bool Required)
{
    if(!Parent)return nullptr;
    const auto* Value=Parent->FirstChildElement(Name);
    if(!Value){if(Required)Error(Parent,TEXT("Required element is missing: ")+FString(UTF8_TO_TCHAR(Name)));return nullptr;}
    Used.Add(Value);
    if(Value->NextSiblingElement(Name))Error(Value,TEXT("Duplicate singleton element."));
    return Value;
}
TArray<FReader::FElement*> FReader::Children(FElement* Parent,const ANSICHAR* Name)
{
    TArray<FElement*> Result;
    if(Parent)for(auto* Value=Parent->FirstChildElement(Name);Value;Value=Value->NextSiblingElement(Name)){Used.Add(Value);Result.Add(Value);}
    return Result;
}
bool FReader::Attribute(FElement* Element,const ANSICHAR* Name,FString& Value,bool Required)
{
    if(!Element)return false;
    const char* Text=Element->Attribute(Name);
    if(!Text){if(Required)Error(Element,TEXT("Required attribute is missing."),TEXT("/@")+FString(UTF8_TO_TCHAR(Name)));return false;}
    UsedAttributes.FindOrAdd(Element).Add(UTF8_TO_TCHAR(Name));Value=UTF8_TO_TCHAR(Text);return true;
}
bool FReader::Text(FElement* Element,FString& Value)
{
    if(!Element)return false;
    ReadText.Add(Element);
    if(Element->FirstChildElement()){Error(Element,TEXT("Expected scalar text, not nested elements."));return false;}
    FString Next;
    for(auto* Node=Element->FirstChild();Node;Node=Node->NextSibling())if(auto* Text=Node->ToText())Next+=UTF8_TO_TCHAR(Text->Value());
    Value=MoveTemp(Next);return true;
}
bool FReader::StrictNumber(const FString& Text,double& Value)
{
    const FString S=Text.TrimStartAndEnd();int32 I=0,Digits=0;bool NonzeroMantissa=false;
    auto Digit=[&]{return I<S.Len()&&S[I]>=TEXT('0')&&S[I]<=TEXT('9');};
    if(I<S.Len()&&(S[I]==TEXT('+')||S[I]==TEXT('-')))++I;
    while(Digit()){NonzeroMantissa|=S[I]!=TEXT('0');++I;++Digits;}
    if(I<S.Len()&&S[I]==TEXT('.')){++I;while(Digit()){NonzeroMantissa|=S[I]!=TEXT('0');++I;++Digits;}}
    if(!Digits)return false;
    if(I<S.Len()&&(S[I]==TEXT('e')||S[I]==TEXT('E')))
    {++I;if(I<S.Len()&&(S[I]==TEXT('+')||S[I]==TEXT('-')))++I;int32 Exponent=0;while(Digit()){++I;++Exponent;}if(!Exponent)return false;}
    if(I!=S.Len())return false;
    const double Next=FCString::Atod(*S);if(!FMath::IsFinite(Next)||(Next==0&&NonzeroMantissa))return false;Value=Next;return true;
}
bool FReader::Number(FElement* Element,double& Value)
{
    FString S;if(!Text(Element,S))return false;
    if(!StrictNumber(S,Value)){Error(Element,TEXT("Expected one finite decimal number with no trailing characters."));return false;}
    return true;
}
bool FReader::Boolean(FElement* Element,bool& Value)
{
    FString S;if(!Text(Element,S))return false;S.TrimStartAndEndInline();
    if(S.Equals(TEXT("true"),ESearchCase::IgnoreCase)||S==TEXT("1")){Value=true;return true;}
    if(S.Equals(TEXT("false"),ESearchCase::IgnoreCase)||S==TEXT("0")){Value=false;return true;}
    Error(Element,TEXT("Expected true, false, 1 or 0."));return false;
}
bool FReader::Vector(FElement* Element,int32 Count,TArray<double>& Values)
{
    FString S;if(!Text(Element,S))return false;TArray<FString> Parts;S.ParseIntoArrayWS(Parts);
    if(Parts.Num()!=Count){Error(Element,FString::Printf(TEXT("Expected exactly %d finite decimal values."),Count));return false;}
    TArray<double> Next;for(const auto& Part:Parts){double Number;if(!StrictNumber(Part,Number)){Error(Element,TEXT("Invalid vector or pose number."));return false;}Next.Add(Number);}
    Values=MoveTemp(Next);return true;
}
void FReader::CheckUnused(FElement* Element)
{
    if(!Used.Contains(Element)){Error(Element,TEXT("Unsupported sensor element."));return;}
    if(!ReadText.Contains(Element))for(auto* Node=Element->FirstChild();Node;Node=Node->NextSibling())
        if(auto* T=Node->ToText();T&&!FString(UTF8_TO_TCHAR(T->Value())).TrimStartAndEnd().IsEmpty())
        {Error(Element,TEXT("Unexpected scalar text in a sensor container."));break;}
    const auto* Attributes=UsedAttributes.Find(Element);
    for(auto* A=Element->FirstAttribute();A;A=A->Next())if(!Attributes||!Attributes->Contains(UTF8_TO_TCHAR(A->Name())))Error(Element,TEXT("Unsupported sensor attribute."),TEXT("/@")+FString(UTF8_TO_TCHAR(A->Name())));
    for(auto* Child=Element->FirstChildElement();Child;Child=Child->NextSiblingElement())CheckUnused(Child);
}
bool FReader::Finish(){if(Root())CheckUnused(Root());return Issues.IsEmpty();}
}
