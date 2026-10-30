#include "SensorEnvironmentalDataset.h"
#include "SensorTypes.h"

bool FEnvironmentalFieldReference::Validate(FString& Error) const
{
    if(static_cast<uint8>(Coordinates)>static_cast<uint8>(EEnvironmentalCoordinates::GeodeticRadians)||!FMath::IsFinite(GazeboHeadingRad))
    {Error=TEXT("Unknown environmental coordinate frame or nonfinite heading.");return false;}
    Error.Reset();return true;
}
bool FEnvironmentalFieldReference::LookupCoordinates(const FSensorPhysicsState& State,const FVector& P,FVector& Out,FString& Error) const
{
    if(!Validate(Error))return false;
    if(!State.IsValid()||P.ContainsNaN()){Error=TEXT("Environmental lookup needs a valid physics state and finite mount position.");return false;}
    FVector Result=P;
    switch(Coordinates)
    {
        case EEnvironmentalCoordinates::WorldNed:break;
        case EEnvironmentalCoordinates::WorldEnu:Result=XoviumSensors::NedToEnu(P);break;
        case EEnvironmentalCoordinates::GazeboLocal:Result=XoviumSensors::NedToGazeboLocal(P,GazeboHeadingRad);break;
        case EEnvironmentalCoordinates::Ecef:if(!XoviumSensors::PositionNedToEcef(State,P,Result,Error))return false;break;
        case EEnvironmentalCoordinates::GeodeticDegrees:
        case EEnvironmentalCoordinates::GeodeticRadians:
        {
            FGpsMeasurement Geo;
            if(!XoviumSensors::GeographicState(State,P,FVector::ZeroVector,EGpsGeoreference::Wgs84,Geo,Error))return false;
            Result=FVector(Geo.LatitudeDeg,Geo.LongitudeDeg,Geo.AltitudeM);
            if(Coordinates==EEnvironmentalCoordinates::GeodeticRadians){Result.X=FMath::DegreesToRadians(Result.X);Result.Y=FMath::DegreesToRadians(Result.Y);}
            break;
        }
    }
    if(Result.ContainsNaN()){Error=TEXT("Environmental coordinate conversion produced a nonfinite position.");return false;}
    Out=Result;Error.Reset();return true;
}
bool FCompiledSensorEnvironmentalDataset::Compile(const FSensorEnvironmentalDataset& Input,TSharedPtr<const FCompiledSensorEnvironmentalDataset>& Out,FString& Error)
{
    if(!Input.Reference.Validate(Error))return false;
    if(Input.Variables.IsEmpty()||Input.Variables.Num()>MaxVariables)
    {Error=TEXT("An environmental dataset requires 1..64 named variables.");return false;}
    int64 PointCount=0;
    // Validate the whole aggregate before allocating any compiled variable.
    for(int32 I=0;I<Input.Variables.Num();++I)
    {
        const auto& V=Input.Variables[I];PointCount+=V.Field.Points.Num();
        // Gazebo CSV keys preserve whitespace and case, including a CR from Unix-dialect input.
        if(V.Name.IsEmpty()||V.Name.Len()>256||V.Units.Len()>64)
        {Error=TEXT("Environmental variable names require 1..256 characters; units allow 64 characters.");return false;}
        for(int32 J=0;J<I;++J)if(V.Name.Equals(Input.Variables[J].Name,ESearchCase::CaseSensitive))
        {Error=TEXT("Duplicate environmental variable: ")+V.Name;return false;}
    }
    if(PointCount>FCompiledSensorScalarField::MaxPoints)
    {Error=TEXT("An environmental dataset supports at most 2000000 samples across all variables.");return false;}
    auto Result=MakeShared<FCompiledSensorEnvironmentalDataset>();Result->Info.Reference=Input.Reference;Result->Info.bStaticTime=Input.bStaticTime;Result->Info.Revision=FGuid::NewGuid();
    for(const auto& V:Input.Variables)
    {
        auto& Compiled=Result->Variables.AddDefaulted_GetRef();Compiled.Name=V.Name;Compiled.Units=V.Units;
        if(!FCompiledSensorScalarField::Compile(V.Field,Compiled.Field,Error)){Error=V.Name+TEXT(": ")+Error;return false;}
        Result->Info.VariableNames.Add(V.Name);Result->Info.StoredPointCount+=Compiled.Field->GetStoredPointCount();Result->Info.DuplicatePointCount+=Compiled.Field->GetDuplicatePointCount();
    }
    Out=Result;Error.Reset();return true;
}
const FCompiledEnvironmentalVariable* FCompiledSensorEnvironmentalDataset::FindVariable(const FString& Name) const
{return Variables.FindByPredicate([&](const auto& V){return V.Name.Equals(Name,ESearchCase::CaseSensitive);});}
