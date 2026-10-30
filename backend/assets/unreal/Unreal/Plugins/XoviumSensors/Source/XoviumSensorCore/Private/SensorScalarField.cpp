/* Grid interpolation and cursor semantics adapted from gz-math 9.3.0:
 * TimeVaryingVolumetricGridLookupField.hh, detail/AxisIndex.hh and detail/InterpolationPoint.hh.
 * Copyright (C) 2022 Open Source Robotics Foundation. Apache License 2.0.
 * See ThirdParty/Gazebo-Apache-2.0.txt and ThirdParty/NOTICE.
 * Xovium changes: immutable sparse UE storage, bounded transactional compilation,
 * revision-bound cursors, allocation-free queries and finite-output validation.
 */
#include "SensorScalarField.h"
#include "Algo/BinarySearch.h"
#include "Algo/Unique.h"

namespace
{
// UE hashes floating-point bit patterns; std::map<double> treats -0 and +0 as one key.
double CanonicalTime(double Time){return Time==0?0.:Time;}
void SortUnique(TArray<double>& Axis)
{Axis.Sort();Axis.SetNum(Algo::Unique(Axis),EAllowShrinking::No);}
struct FCorner {FVector Position;double Value=0;};
// Gazebo's normalization leaves vectors with length <=1e-6 unchanged.
FVector GridNormal(const FVector& V)
{const double Length=V.Size();return Length>1.e-6?V/Length:V;}
double Line(const FCorner& A,const FCorner& B,const FVector& P)
{
    const double T=(P-B.Position).Size()/(A.Position-B.Position).Size();
    return (1-T)*B.Value+T*A.Value;
}
double Plane(const FCorner* C,const FVector& P)
{
    const FVector Unit=GridNormal(C[1].Position-C[0].Position);
    const FVector P0=FVector::DotProduct(P-C[0].Position,Unit)*Unit+C[0].Position;
    const FVector P1=FVector::DotProduct(P-C[2].Position,Unit)*Unit+C[2].Position;
    return Line({P0,Line(C[0],C[1],P0)},{P1,Line(C[2],C[3],P1)},P);
}
FVector Project(const FCorner* C,const FVector& P)
{
    const FVector Unit=GridNormal(FVector::CrossProduct(C[1].Position-C[0].Position,C[2].Position-C[0].Position));
    return P-FVector::DotProduct(Unit,P-C[0].Position)*Unit;
}
bool AxisBounds(const TArray<double>& Axis,double Position,int32& First,int32& Last)
{
    const int32 Upper=Algo::LowerBound(Axis,Position);
    if(Upper==Axis.Num())return false;
    // The source snaps only to the upper neighbour. Just above the maximum is outside.
    if(FMath::Abs(Axis[Upper]-Position)<1.e-6){First=Last=Upper;return true;}
    if(Upper==0)return false;
    First=Upper-1;Last=Upper;return true;
}
}

bool FCompiledSensorScalarField::Compile(const FSensorScalarField& Input,TSharedPtr<const FCompiledSensorScalarField>& Out,FString& Error)
{
    if(Input.Points.IsEmpty()||Input.Points.Num()>MaxPoints)
    {Error=TEXT("An environmental field requires 1..2000000 samples.");return false;}
    TSet<double> UniqueTimes;
    for(const auto& P:Input.Points)
    {
        if(!FMath::IsFinite(P.TimeSeconds)||FMath::Abs(P.TimeSeconds)>1.e12||P.Coordinates.ContainsNaN()
            ||P.Coordinates.GetAbsMax()>1.e12||!FMath::IsFinite(P.Value))
        {Error=TEXT("Environmental samples require finite values and coordinates/times within +/-1e12.");return false;}
        UniqueTimes.Add(CanonicalTime(P.TimeSeconds));
        if(UniqueTimes.Num()>MaxTimeSlices)
        {Error=TEXT("An environmental field supports at most 4096 time slices.");return false;}
    }
    auto Result=MakeShared<FCompiledSensorScalarField>();Result->FieldId=FGuid::NewGuid();
    TArray<double> Times=UniqueTimes.Array();Times.Sort();Result->Slices.SetNum(Times.Num());
    TMap<double,int32> TimeIndices;
    for(int32 I=0;I<Times.Num();++I){TimeIndices.Add(Times[I],I);Result->Slices[I].TimeSeconds=Times[I];}
    for(const auto& P:Input.Points)
    {
        auto& Slice=Result->Slices[TimeIndices.FindChecked(CanonicalTime(P.TimeSeconds))];
        for(int32 Axis=0;Axis<3;++Axis)Slice.Axes[Axis].Add(P.Coordinates[Axis]);
    }
    for(auto& Slice:Result->Slices)for(auto& Axis:Slice.Axes)SortUnique(Axis);
    // Keep source insertion order so a duplicate position replaces its earlier value.
    for(const auto& P:Input.Points)
    {
        auto& Slice=Result->Slices[TimeIndices.FindChecked(CanonicalTime(P.TimeSeconds))];
        const FIntVector Index(Algo::LowerBound(Slice.Axes[0],P.Coordinates.X),Algo::LowerBound(Slice.Axes[1],P.Coordinates.Y),Algo::LowerBound(Slice.Axes[2],P.Coordinates.Z));
        if(Slice.Values.Contains(Index))++Result->DuplicatePointCount;else ++Result->StoredPointCount;
        Slice.Values.Add(Index,P.Value);
    }
    Out=Result;Error.Reset();return true;
}

TOptional<double> FCompiledSensorScalarField::FSlice::Sample(const FVector& P) const
{
    FIntVector First,Last;
    for(int32 Axis=0;Axis<3;++Axis)if(!AxisBounds(Axes[Axis],P[Axis],First[Axis],Last[Axis]))return {};
    FCorner Corners[8];int32 Count=0;
    for(int32 X=First.X;X<=Last.X;++X)for(int32 Y=First.Y;Y<=Last.Y;++Y)for(int32 Z=First.Z;Z<=Last.Z;++Z)
    {
        auto& C=Corners[Count++];C.Position=FVector(Axes[0][X],Axes[1][Y],Axes[2][Z]);
        if(const double* Value=Values.Find(FIntVector(X,Y,Z)))C.Value=*Value;
    }
    if(Count==1)return Corners[0].Value;
    if(Count==2)return Line(Corners[0],Corners[1],P);
    if(Count==4)return Plane(Corners,P);
    const FVector P0=Project(Corners,P),P1=Project(Corners+4,P);
    return Line({P0,Plane(Corners,P0)},{P1,Plane(Corners+4,P1)},P);
}

FSensorScalarFieldSession FCompiledSensorScalarField::CreateSession() const
{FSensorScalarFieldSession S;S.FieldId=FieldId;S.SliceIndex=Slices.IsEmpty()?INDEX_NONE:0;return S;}
bool FCompiledSensorScalarField::IsValid(const FSensorScalarFieldSession& S) const
{return FieldId.IsValid()&&S.FieldId==FieldId&&Slices.IsValidIndex(S.SliceIndex);}
bool FCompiledSensorScalarField::StepTo(FSensorScalarFieldSession& S,double Time) const
{
    if(!IsValid(S)||!FMath::IsFinite(Time)||S.SliceIndex+1==Slices.Num()||Time<Slices[S.SliceIndex].TimeSeconds)
    {S.SliceIndex=INDEX_NONE;return false;}
    while(S.SliceIndex+1<Slices.Num()&&Slices[S.SliceIndex+1].TimeSeconds<=Time)++S.SliceIndex;
    S.TimeSeconds=Time;return true;
}
bool FCompiledSensorScalarField::LookUp(const FSensorScalarFieldSession& S,const FVector& P,double& Value) const
{
    if(!IsValid(S)||P.ContainsNaN())return false;
    const auto& Current=Slices[S.SliceIndex];const auto A=Current.Sample(P);TOptional<double> Result=A;
    if(S.SliceIndex+1<Slices.Num())
    {
        const auto& Next=Slices[S.SliceIndex+1];const auto B=Next.Sample(P);
        if(!A.IsSet())Result=B;
        else if(B.IsSet())
        {
            const double T=(S.TimeSeconds-Next.TimeSeconds)/(Current.TimeSeconds-Next.TimeSeconds);
            Result=(1-T)*B.GetValue()+T*A.GetValue();
        }
    }
    if(!Result.IsSet()||!FMath::IsFinite(Result.GetValue()))return false;
    Value=Result.GetValue();return true;
}
