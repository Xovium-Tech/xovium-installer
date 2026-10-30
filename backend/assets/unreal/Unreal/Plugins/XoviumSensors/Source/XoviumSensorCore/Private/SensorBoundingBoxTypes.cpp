// Bounding-box mode semantics and PCA follow gz-rendering 10.0.2 / gz-math 9.3.0.
// Copyright (C) 2021 Open Source Robotics Foundation
// Licensed under Apache-2.0; see ThirdParty/NOTICE and Gazebo-Apache-2.0.txt.
// UE changes: persistent identities, FRD coordinates, strict validation and near-plane clipping.
#include "SensorBoundingBoxTypes.h"
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

namespace
{
bool IdentityValid(const FSensorObjectIdentity& O)
{return !O.ObjectKey.IsEmpty()&&O.ClassId>=0&&O.ClassId<=255&&O.InstanceId>0&&O.InstanceId<=65535&&O.CaptureToken>0&&O.CaptureToken<=0xffffff;}
bool SameObject(const FSensorObjectIdentity& A,const FSensorObjectIdentity& B)
{return A.ObjectKey==B.ObjectKey&&A.ClassId==B.ClassId&&A.InstanceId==B.InstanceId&&A.CaptureToken==B.CaptureToken;}
FVector2D Project(const FCameraIntrinsics& K,const FVector& P)
{return FVector2D(K.Cx+(K.Fx*P.Y+K.Skew*P.Z)/P.X,K.Cy+K.Fy*P.Z/P.X);}
bool GeometryValid(const FSensorBoxGeometry& G)
{
    if(!G.bGeometryAvailable||G.VerticesFrdM.IsEmpty()||G.BoundsCenterFrdM.ContainsNaN()||G.BoundsSizeM.ContainsNaN()||G.BoundsSizeM.GetMin()<0||G.BoundsBoxToSensorFrd.ContainsNaN()||!G.BoundsBoxToSensorFrd.IsNormalized()||G.TriangleIndices.Num()%3)return false;
    for(const auto& P:G.VerticesFrdM)if(P.ContainsNaN())return false;
    for(int32 I:G.TriangleIndices)if(!G.VerticesFrdM.IsValidIndex(I))return false;
    return true;
}
bool PcaBox(const TArray<const FSensorBoxGeometry*>& Parts,FSensorBoundingBox& Box)
{
    // Work in Ogre view axes to preserve Gazebo's eigenvector ordering.
    Eigen::Vector3d Mean=Eigen::Vector3d::Zero();int64 Count=0;
    auto E=[](const FVector& P){const auto V=XoviumSensors::FrdToOgreView(P);return Eigen::Vector3d(V.X,V.Y,V.Z);};
    for(const auto* G:Parts)for(const auto& P:G->VerticesFrdM){Mean+=E(P);++Count;}
    if(!Count)return false;Mean/=double(Count);
    Eigen::Matrix3d Cov=Eigen::Matrix3d::Zero();
    for(const auto* G:Parts)for(const auto& P:G->VerticesFrdM){const Eigen::Vector3d D=E(P)-Mean;Cov.noalias()+=D*D.transpose();}
    Cov/=double(Count);Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> Solver(Cov);if(Solver.info()!=Eigen::Success)return false;
    Eigen::Matrix3d Axes=Solver.eigenvectors();Axes.col(2)=Axes.col(0).cross(Axes.col(1));
    Eigen::Vector3d Min=Eigen::Vector3d::Constant(TNumericLimits<double>::Max()),Max=-Min;
    for(const auto* G:Parts)for(const auto& P:G->VerticesFrdM){const Eigen::Vector3d Q=Axes.transpose()*(E(P)-Mean);Min=Min.cwiseMin(Q);Max=Max.cwiseMax(Q);}
    const Eigen::Vector3d Center=Axes*((Min+Max)*.5)+Mean,Size=Max-Min;const Eigen::Quaterniond Q(Axes);
    Box.CenterFrdM=XoviumSensors::OgreViewToFrd(FVector(Center.x(),Center.y(),Center.z()));Box.SizeM=FVector(Size.x(),Size.y(),Size.z());Box.BoxToSensorFrd=XoviumSensors::OgreBoxRotationToFrd(FQuat(Q.x(),Q.y(),Q.z(),Q.w()));return true;
}
}
bool FBoundingBoxConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(uint8(Mode)>uint8(ESensorBoundingBoxMode::Oriented3D)||MinimumVisiblePixels<1||MinimumVisiblePixels>8388608)Error=TEXT("Bounding boxes require visible_2d, full_2d or 3d mode and a minimum visible pixel count in [1,8388608].");
    TSet<int32> Seen;for(int32 C:Classes){if(C<0||C>=255||Seen.Contains(C)){Error=TEXT("Bounding-box class filters must contain unique IDs 0-254; 255 is background.");break;}Seen.Add(C);}
    if(Error.IsEmpty()&&bDrawBoxes&&!bPublishImage)Error=TEXT("Bounding-box overlays require image publication.");
    return Error.IsEmpty();
}
bool FBoundingBoxMeasurement::Validate() const
{
    const int64 N=int64(Width)*Height;
    if(Width<1||Height<1||N>8388608||TimeUs<0||DeliveryTimeUs<0||SkippedCaptures<0||uint8(Mode)>uint8(ESensorBoundingBoxMode::Oriented3D)||(!Rgb8.IsEmpty()&&Rgb8.Num()!=3*N)||(bHasOverlay&&Rgb8.IsEmpty())||!Calibration.Effective.Validate()||CapturePositionNedM.ContainsNaN()||CaptureFrdToNed.ContainsNaN()||!CaptureFrdToNed.IsNormalized())return false;
    TSet<FString> Keys;TSet<uint32> Ids;TSet<int32> ObjectTokens;int64 Pixels=0;
    for(const auto& B:Boxes)
    {
        const auto& O=B.Object;const uint32 Id=(uint32(O.ClassId)<<16)|O.InstanceId;
        if(!IdentityValid(O)||O.ClassId==255||Keys.Contains(O.ObjectKey)||Ids.Contains(Id)||ObjectTokens.Contains(O.CaptureToken)||B.VisiblePixels<1||B.VisiblePixels>N)return false;
        Keys.Add(O.ObjectKey);Ids.Add(Id);ObjectTokens.Add(O.CaptureToken);Pixels+=B.VisiblePixels;
        if(Mode==ESensorBoundingBoxMode::Oriented3D)
        {if(B.CenterFrdM.ContainsNaN()||B.SizeM.ContainsNaN()||B.SizeM.GetMin()<0||B.BoxToSensorFrd.ContainsNaN()||!B.BoxToSensorFrd.IsNormalized())return false;}
        else if(B.MinPixel.ContainsNaN()||B.MaxPixel.ContainsNaN()||B.MinPixel.X<0||B.MinPixel.Y<0||B.MaxPixel.X>=Width||B.MaxPixel.Y>=Height||B.MinPixel.X>B.MaxPixel.X||B.MinPixel.Y>B.MaxPixel.Y)return false;
    }
    return Pixels<=N;
}
FVector XoviumSensors::OgreViewToFrd(const FVector& V){return FVector(-V.Z,V.X,-V.Y);}
FVector XoviumSensors::FrdToOgreView(const FVector& V){return FVector(V.Y,-V.Z,-V.X);}
FQuat XoviumSensors::OgreBoxRotationToFrd(const FQuat& Q)
{return (FQuat(-.5,-.5,.5,.5)*Q*FQuat(1,0,0,0)).GetNormalized();}

bool XoviumSensors::CalculateBoundingBoxes(const FBoundingBoxConfiguration& C,const FCameraCalibration& K,int32 W,int32 H,double Near,const TArray<int32>& Tokens,const TArray<FSensorBoxGeometry>& Geometry,FBoundingBoxMeasurement& Out,FString& Error)
{
    Error.Reset();const int64 N=int64(W)*H;
    if(!C.Validate(Error))return false;
    if(W<1||H<1||N>8388608||Tokens.Num()!=N||!K.Effective.Validate()||!FMath::IsFinite(Near)||Near<=0){Error=TEXT("Invalid bounding-box extent, calibration, near plane or label buffer.");return false;}
    TMap<int32,const FSensorBoxGeometry*> ByToken;TMap<FString,FSensorObjectIdentity> Identities;TMap<uint32,FString> IdKeys;TMap<int32,FString> TokenKeys;
    for(const auto& G:Geometry)
    {
        const auto& O=G.Object;const uint32 Id=(uint32(O.ClassId)<<16)|O.InstanceId;const auto* Existing=Identities.Find(O.ObjectKey);const auto* IdKey=IdKeys.Find(Id);const auto* TokenKey=TokenKeys.Find(O.CaptureToken);
        if(!IdentityValid(O)||G.PrimitiveToken<1||G.PrimitiveToken>0xffffff||ByToken.Contains(G.PrimitiveToken)||(Existing&&!SameObject(*Existing,O))||(IdKey&&*IdKey!=O.ObjectKey)||(TokenKey&&*TokenKey!=O.ObjectKey)){Error=TEXT("Bounding-box identities or primitive tokens are inconsistent.");return false;}
        ByToken.Add(G.PrimitiveToken,&G);Identities.Add(O.ObjectKey,O);IdKeys.Add(Id,O.ObjectKey);TokenKeys.Add(O.CaptureToken,O.ObjectKey);
    }
    struct FVisible{FVector2D Min,Max;int32 Pixels=0;TSet<int32> Parts;};TMap<FString,FVisible> Visible;
    for(int32 I=0;I<N;++I)
    {
        if(!Tokens[I])continue;const auto* Found=ByToken.Find(Tokens[I]);if(!Found){Error=FString::Printf(TEXT("Unknown bounding-box primitive token %d."),Tokens[I]);return false;}
        const auto& O=(*Found)->Object;if(O.ClassId==255||(!C.Classes.IsEmpty()&&!C.Classes.Contains(O.ClassId)))continue;
        auto& V=Visible.FindOrAdd(O.ObjectKey);const FVector2D P(I%W,I/W);if(!V.Pixels){V.Min=V.Max=P;}else{V.Min.X=FMath::Min(V.Min.X,P.X);V.Min.Y=FMath::Min(V.Min.Y,P.Y);V.Max.X=FMath::Max(V.Max.X,P.X);V.Max.Y=FMath::Max(V.Max.Y,P.Y);}++V.Pixels;V.Parts.Add(Tokens[I]);
    }
    FBoundingBoxMeasurement Result;Result.Width=W;Result.Height=H;Result.Mode=C.Mode;Result.Calibration=K;
    TArray<FString> Keys;Visible.GetKeys(Keys);Keys.Sort();
    for(const auto& Key:Keys)
    {
        const auto& V=Visible[Key];if(V.Pixels<C.MinimumVisiblePixels)continue;
        FSensorBoundingBox B;B.Object=Identities[Key];B.VisiblePixels=V.Pixels;B.MinPixel=V.Min;B.MaxPixel=V.Max;
        if(C.Mode!=ESensorBoundingBoxMode::Visible2D)
        {
            TArray<int32> PartTokens=V.Parts.Array();PartTokens.Sort();TArray<const FSensorBoxGeometry*> Parts;
            for(int32 Token:PartTokens){const auto* G=ByToken[Token];if(!GeometryValid(*G)){Error=TEXT("Visible primitive has no supported capture-time mesh geometry: ")+Key+TEXT(". ")+G->Diagnostic;return false;}Parts.Add(G);}
            if(C.Mode==ESensorBoundingBoxMode::Oriented3D)
            {
                if(Parts.Num()==1){B.CenterFrdM=Parts[0]->BoundsCenterFrdM;B.SizeM=Parts[0]->BoundsSizeM;B.BoxToSensorFrd=Parts[0]->BoundsBoxToSensorFrd;}
                else if(!PcaBox(Parts,B)){Error=TEXT("Unable to compute grouped mesh PCA box.");return false;}
            }
            else
            {
                bool HasPoint=false;FVector2D Min,Max;
                auto Add=[&](const FVector& P){const auto Q=Project(K.Effective,P);if(!HasPoint){Min=Max=Q;HasPoint=true;}else{Min.X=FMath::Min(Min.X,Q.X);Min.Y=FMath::Min(Min.Y,Q.Y);Max.X=FMath::Max(Max.X,Q.X);Max.Y=FMath::Max(Max.Y,Q.Y);}};
                for(const auto* G:Parts)
                {
                    bool Behind=false;for(const auto& P:G->VerticesFrdM){if(P.X>=Near)Add(P);else Behind=true;}
                    if(Behind&&G->TriangleIndices.IsEmpty()){Error=TEXT("Near-plane mesh clipping requires triangle indices.");return false;}
                    if(Behind)for(int32 I=0;I<G->TriangleIndices.Num();I+=3)for(int32 E=0;E<3;++E)
                    {
                        const auto& A=G->VerticesFrdM[G->TriangleIndices[I+E]];const auto& Z=G->VerticesFrdM[G->TriangleIndices[I+(E+1)%3]];
                        if((A.X<Near)!=(Z.X<Near))Add(A+(Z-A)*((Near-A.X)/(Z.X-A.X)));
                    }
                }
                if(!HasPoint){Error=TEXT("Visible geometry has no projection in front of the near plane.");return false;}
                B.MinPixel=FVector2D(FMath::Clamp(Min.X,0.,double(W-1)),FMath::Clamp(Min.Y,0.,double(H-1)));B.MaxPixel=FVector2D(FMath::Clamp(Max.X,0.,double(W-1)),FMath::Clamp(Max.Y,0.,double(H-1)));
            }
        }
        Result.Boxes.Add(MoveTemp(B));
    }
    if(!Result.Validate()){Error=TEXT("Bounding-box output failed validation.");return false;}Out=MoveTemp(Result);return true;
}

bool XoviumSensors::DrawBoundingBoxes(FBoundingBoxMeasurement& M,double Near)
{
    if(!M.Validate()||M.Rgb8.IsEmpty()||!FMath::IsFinite(Near)||Near<=0)return false;
    auto Line=[&](FVector2D A,FVector2D B)
    {
        if(A.ContainsNaN()||B.ContainsNaN())return;const FVector2D D=B-A;double Lo=0,Hi=1;
        auto Clip=[&](double P,double Q){if(P==0)return Q>=0;const double T=Q/P;if(P<0)Lo=FMath::Max(Lo,T);else Hi=FMath::Min(Hi,T);return Lo<=Hi;};
        if(!Clip(-D.X,A.X)||!Clip(D.X,M.Width-1-A.X)||!Clip(-D.Y,A.Y)||!Clip(D.Y,M.Height-1-A.Y))return;
        B=A+D*Hi;A+=D*Lo;int32 X=int32(A.X),Y=int32(A.Y),X1=int32(B.X),Y1=int32(B.Y);const int32 Dx=FMath::Abs(X1-X),Dy=-FMath::Abs(Y1-Y),Sx=X<X1?1:-1,Sy=Y<Y1?1:-1;int32 E=Dx+Dy;
        for(;;){const int32 I=3*(Y*M.Width+X);M.Rgb8[I]=0;M.Rgb8[I+1]=255;M.Rgb8[I+2]=0;if(X==X1&&Y==Y1)break;const int32 E2=2*E;if(E2>=Dy){E+=Dy;X+=Sx;}if(E2<=Dx){E+=Dx;Y+=Sy;}}
    };
    for(const auto& B:M.Boxes)
    {
        if(M.Mode!=ESensorBoundingBoxMode::Oriented3D){const auto A=B.MinPixel,Z=B.MaxPixel;Line(A,FVector2D(Z.X,A.Y));Line(FVector2D(Z.X,A.Y),Z);Line(Z,FVector2D(A.X,Z.Y));Line(FVector2D(A.X,Z.Y),A);}
        else
        {
            FVector P[8];for(int32 I=0;I<8;++I)P[I]=B.CenterFrdM+B.BoxToSensorFrd.RotateVector(B.SizeM*FVector(I&1?.5:-.5,I&2?.5:-.5,I&4?.5:-.5));
            for(int32 I=0;I<8;++I)for(int32 Bit=1;Bit<=4;Bit*=2)if(!(I&Bit)){FVector A=P[I],Z=P[I|Bit];if(A.X<Near&&Z.X<Near)continue;if(A.X<Near)A+=(Z-A)*((Near-A.X)/(Z.X-A.X));if(Z.X<Near)Z+=(A-Z)*((Near-Z.X)/(A.X-Z.X));Line(Project(M.Calibration.Effective,A),Project(M.Calibration.Effective,Z));}
        }
    }
    M.bHasOverlay=true;return true;
}
