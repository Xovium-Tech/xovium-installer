/* CSV lexical state transitions and table mapping reference gz-common 7.4.0
 * io/src/CSVStreams.cc and io/include/gz/common/DataFrame.hh.
 * Copyright (C) 2022 Open Source Robotics Foundation, Apache License 2.0.
 * See ThirdParty/Gazebo-Apache-2.0.txt and ThirdParty/NOTICE.
 * Native changes: bounded UE storage, complete finite numeric validation,
 * exact row width, duplicate-header rejection and atomic compiled replacement.
 */
#include "EnvironmentalCsv.h"
#include "Dom/JsonObject.h"

bool FEnvironmentalCsvOptions::Validate(FString& Error) const
{
    Error.Reset();const FString Columns[]={TimeColumn,XColumn,YColumn,ZColumn};
    for(int32 I=0;I<4;++I)
    {
        if(Columns[I].IsEmpty()||Columns[I].Len()>256){Error=TEXT("CSV time/x/y/z column names require 1..256 characters.");return false;}
        for(int32 J=0;J<I;++J)if(Columns[I].Equals(Columns[J],ESearchCase::CaseSensitive)){Error=TEXT("CSV time/x/y/z columns must be distinct (names are case-sensitive).");return false;}
    }
    FEnvironmentalFieldReference Reference;Reference.Coordinates=Coordinates;Reference.GazeboHeadingRad=GazeboHeadingRad;return Reference.Validate(Error);
}
bool FEnvironmentalCsvOptions::LoadJson(const TSharedPtr<FJsonObject>& J,FString& Error)
{
    Error.Reset();if(!J){Error=TEXT("CSV options must be an object.");return false;}auto Next=*this;TSet<FName> Seen;
    for(const auto& Field:J->Values)
    {
        FName Key(*Field.Key);if(Key==TEXT("StaticTime"))Key=TEXT("bStaticTime");
        if(Seen.Contains(Key)||!Field.Value){Error=TEXT("Duplicate CSV option: ")+Field.Key;return false;}Seen.Add(Key);bool Valid=false;
        auto String=[&](FString& V){return Field.Value->Type==EJson::String&&Field.Value->TryGetString(V);};
        if(Key==TEXT("TimeColumn"))Valid=String(Next.TimeColumn);else if(Key==TEXT("XColumn"))Valid=String(Next.XColumn);else if(Key==TEXT("YColumn"))Valid=String(Next.YColumn);else if(Key==TEXT("ZColumn"))Valid=String(Next.ZColumn);
        else if(Key==TEXT("bStaticTime"))Valid=Field.Value->Type==EJson::Boolean&&Field.Value->TryGetBool(Next.bStaticTime);
        else if(Key==TEXT("GazeboHeadingRad"))Valid=Field.Value->Type==EJson::Number&&Field.Value->TryGetNumber(Next.GazeboHeadingRad);
        else if(Key==TEXT("Coordinates"))
        {
            FString Name;const TArray<FString> Names{TEXT("WorldNed"),TEXT("WorldEnu"),TEXT("GazeboLocal"),TEXT("Ecef"),TEXT("GeodeticDegrees"),TEXT("GeodeticRadians")};
            if(String(Name)){const int32 Index=Names.IndexOfByPredicate([&](const FString& N){return N.Equals(Name,ESearchCase::CaseSensitive);});if(Index!=INDEX_NONE){Next.Coordinates=EEnvironmentalCoordinates(Index);Valid=true;}}
        }
        if(!Valid){Error=TEXT("Unknown or invalid CSV option: ")+Field.Key;return false;}
    }
    if(!Next.Validate(Error))return false;*this=MoveTemp(Next);return true;
}
namespace
{
bool CsvRow(const FString& Text,int32& Cursor,TArray<FString>& Row,FString& Error)
{
    enum EState {Start,Plain,Quoted,End};EState State=Start;FString Word;Row.Reset();
    for(;;)
    {
        enum EToken {Character,Quote,Comma,Newline,Finish};EToken Token=Finish;TCHAR C=0;
        if(Cursor<Text.Len())
        {
            C=Text[Cursor++];if(C==0){Error=TEXT("CSV cannot contain NUL characters.");return false;}
            if(C==TEXT('"')){if(Cursor<Text.Len()&&Text[Cursor]==TEXT('"')){++Cursor;Token=Character;}else Token=Quote;}
            else Token=C==TEXT(',')?Comma:C==TEXT('\n')?Newline:Character;
        }
        if(State==Quoted)
        {
            if(Token==Quote){State=End;continue;}
            if(Token==Finish){Error=TEXT("Unterminated quoted CSV field.");return false;}
            Word.AppendChar(C);
        }
        else
        {
            if(State==Start){if(Token==Quote){State=Quoted;continue;}State=Plain;}
            if(State==Plain&&Token==Character)Word.AppendChar(C);
            else
            {
                State=End;
                if(Token!=Comma&&Token!=Newline&&Token!=Finish){Error=TEXT("CSV field must end with comma, newline or end of file.");return false;}
                Row.Add(MoveTemp(Word));Word.Reset();
                if(Row.Num()>68){Error=TEXT("CSV supports four coordinate columns and at most 64 variables.");return false;}
                if(Token!=Comma)return true;
                State=Start;
            }
        }
        if(Word.Len()>4096){Error=TEXT("CSV fields must not exceed 4096 characters.");return false;}
    }
}
bool CsvNumber(const FString& Input,double& Value)
{
    const FString Text=Input.TrimStartAndEnd();if(Text.IsEmpty())return false;
    int32 I=0,Digits=0;auto IsDigit=[](TCHAR C){return C>=TEXT('0')&&C<=TEXT('9');};
    if(Text[I]==TEXT('+')||Text[I]==TEXT('-'))++I;
    while(I<Text.Len()&&IsDigit(Text[I])){++I;++Digits;}
    if(I<Text.Len()&&Text[I]==TEXT('.')){++I;while(I<Text.Len()&&IsDigit(Text[I])){++I;++Digits;}}
    if(Digits==0)return false;
    if(I<Text.Len()&&(Text[I]==TEXT('e')||Text[I]==TEXT('E')))
    {
        ++I;if(I<Text.Len()&&(Text[I]==TEXT('+')||Text[I]==TEXT('-')))++I;
        const int32 Start=I;while(I<Text.Len()&&IsDigit(Text[I]))++I;if(I==Start)return false;
    }
    if(I!=Text.Len())return false;Value=FCString::Atod(*Text);return FMath::IsFinite(Value);
}
}
bool XoviumSensors::ParseEnvironmentalDatasetCsv(const FString& Text,const FEnvironmentalCsvOptions& Options,FSensorEnvironmentalDataset& Out,FString& Error,TSharedPtr<const FCompiledSensorEnvironmentalDataset>* Compiled)
{
    Error.Reset();if(!Options.Validate(Error))return false;
    if(Text.IsEmpty()||Text.Len()>64*1024*1024){Error=TEXT("CSV requires a header and samples, at most 64 MiB.");return false;}
    int32 Cursor=0;TArray<FString> Header;if(!CsvRow(Text,Cursor,Header,Error))return false;
    if(Header.Num()<5){Error=TEXT("CSV requires time, x, y, z and at least one variable column.");return false;}
    for(int32 I=0;I<Header.Num();++I)
    {
        if(Header[I].IsEmpty()||Header[I].Len()>256){Error=TEXT("CSV header names require 1..256 characters.");return false;}
        for(int32 J=0;J<I;++J)if(Header[I].Equals(Header[J],ESearchCase::CaseSensitive)){Error=TEXT("Duplicate CSV header: ")+Header[I];return false;}
    }
    const FString Columns[]={Options.TimeColumn,Options.XColumn,Options.YColumn,Options.ZColumn};int32 Axes[4];
    for(int32 I=0;I<4;++I){Axes[I]=Header.IndexOfByPredicate([&](const auto& H){return H.Equals(Columns[I],ESearchCase::CaseSensitive);});if(Axes[I]==INDEX_NONE){Error=TEXT("CSV coordinate column is missing (names are case-sensitive): ")+Columns[I];return false;}}
    FSensorEnvironmentalDataset Next;Next.Reference.Coordinates=Options.Coordinates;Next.Reference.GazeboHeadingRad=Options.GazeboHeadingRad;Next.bStaticTime=Options.bStaticTime;TArray<int32> Values;
    for(int32 I=0;I<Header.Num();++I)if(I!=Axes[0]&&I!=Axes[1]&&I!=Axes[2]&&I!=Axes[3]){Values.Add(I);Next.Variables.AddDefaulted_GetRef().Name=Header[I];}
    int32 RowNumber=1;int64 Samples=0;TArray<FString> Row;TArray<double> Numbers;Numbers.SetNumUninitialized(Header.Num());
    while(Cursor<Text.Len())
    {
        ++RowNumber;
        if(!CsvRow(Text,Cursor,Row,Error)){Error=FString::Printf(TEXT("CSV row %d: %s"),RowNumber,*Error);return false;}
        if(Row.Num()!=Header.Num()){Error=FString::Printf(TEXT("CSV row %d has %d columns; expected %d."),RowNumber,Row.Num(),Header.Num());return false;}
        Samples+=Values.Num();if(Samples>FCompiledSensorScalarField::MaxPoints){Error=TEXT("CSV exceeds 2000000 total variable samples.");return false;}
        for(int32 I=0;I<Row.Num();++I)if(!CsvNumber(Row[I],Numbers[I])){Error=FString::Printf(TEXT("CSV row %d, column %s requires a complete finite number."),RowNumber,*Header[I]);return false;}
        for(int32 I=0;I<Values.Num();++I){auto& Point=Next.Variables[I].Field.Points.AddDefaulted_GetRef();Point.TimeSeconds=Numbers[Axes[0]];Point.Coordinates=FVector(Numbers[Axes[1]],Numbers[Axes[2]],Numbers[Axes[3]]);Point.Value=Numbers[Values[I]];}
    }
    TSharedPtr<const FCompiledSensorEnvironmentalDataset> Validated;if(!FCompiledSensorEnvironmentalDataset::Compile(Next,Validated,Error))return false;
    Out=MoveTemp(Next);if(Compiled)*Compiled=MoveTemp(Validated);return true;
}
