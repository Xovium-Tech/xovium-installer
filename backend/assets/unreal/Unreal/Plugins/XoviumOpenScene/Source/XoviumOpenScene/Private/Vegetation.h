#pragma once

#include "CoreMinimal.h"
#include "LidarPointCloud.h"

namespace OpenScene
{
struct FSample { float North, East, Up; uint8 Red, Green, Blue, Class; };

// This reconstruction is for the flight picture only. Never write these points
// to the survey, a collision mesh or a sensor. Input positions are tile-local m.
class FVegetation
{
    static constexpr int32 Grid = 200;
    const int32 Limit;
    static constexpr float Cell = 2.f;
    struct FBin
    {
        float Ground = 0, Top = 0, Score = 0, Distance = 1.1f, Light = 1.f;
        int32 GroundCount = 0, Returns = 0, Tip = INDEX_NONE, Owner = INDEX_NONE;
    };
    struct FTree
    {
        FVector3f Base, Hue;
        float Height, Radius;
    };
    TArray<FBin> Bins;
    TArray<FTree> Trees;
    const TArray<uint8>& Image;
    int32 Size;
    FRandomStream Random;
    TArray<FLidarPointCloudPoint>& Out;

    static int32 Index(float North, float East)
    {
        const int32 Row = FMath::Clamp(FMath::FloorToInt(North/Cell)+Grid/2,0,Grid-1);
        const int32 Col = FMath::Clamp(FMath::FloorToInt(East/Cell)+Grid/2,0,Grid-1);
        return Row*Grid+Col;
    }

    template<typename Func>
    void Around(int32 I, int32 R, Func Apply) const
    {
        const int32 Row = I/Grid, Col = I%Grid;
        for (int32 X=FMath::Max(0,Row-R); X<=FMath::Min(Grid-1,Row+R); ++X)
            for (int32 Y=FMath::Max(0,Col-R); Y<=FMath::Min(Grid-1,Col+R); ++Y)
                Apply(X*Grid+Y);
    }

    // The high bit is private to the flight foliage cache. The survey
    // channel retains the original classes and contains no inferred trees.
    static bool IsLeaf(const FSample& P) { return (P.Class&127)>=3 && (P.Class&127)<=5; }
    static FVector3f Palette(const FSample& P,FVector3f Fallback)
    {
        return (P.Class&128) ? FVector3f(P.Red,P.Green,P.Blue) : Fallback;
    }
    float Range(float Low, float High) { return Random.FRandRange(Low,High); }

    // Sample the identical north-up swatch used by the roof and ground shader.
    // Avoid inheriting pavement, white roofs and deep cast shadows as leaf colours.
    FVector3f LeafColour(float North, float East, const FVector3f& Fallback, bool Count=false)
    {
        if (Image.IsEmpty()) return Fallback;
        const int32 X = FMath::FloorToInt((.5f+East/512.f)*Size);
        const int32 Y = FMath::FloorToInt((.5f-North/512.f)*Size);
        if (X<0 || Y<0 || X>=Size || Y>=Size) return Fallback;
        const uint8* BGRA = Image.GetData() + 4*(Y*Size+X);
        if (BGRA[3]<128) return Fallback;
        if (Count) ++PhotoSamples;
        const float R=BGRA[2], G=BGRA[1], B=BGRA[0];
        const float L = FMath::Clamp(.32f*R+.55f*G+.13f*B,38.f,154.f);
        const float Warm = FMath::Clamp(R-G,-28.f,26.f);
        const float Yellow = FMath::Clamp(G-B,-6.f,42.f);
        const FVector3f Leaf(21.f+.62f*L+Warm*.77f, 35.f+.66f*L+Yellow*.21f, 22.f+.49f*L-Yellow*.39f);
        return FMath::Lerp(Fallback, Leaf, G>B && R-G<24.f ? .82f : .52f);
    }

    void GroundAndHeights(const TArray<FSample>& Input)
    {
        Bins.SetNum(Grid*Grid);
        for (const FSample& P : Input)
        {
            if (P.Class != 2) continue;
            FBin& B = Bins[Index(P.North,P.East)];
            B.Ground += P.Up;
            ++B.GroundCount;
        }
        // A ground hit at a tree's base is rare. Fill holes from surrounding
        // class 2 returns in simultaneous passes, without inventing a flat datum.
        TArray<int32> Missing;
        for (int32 I=0; I<Bins.Num(); ++I)
        {
            FBin& B = Bins[I];
            if (B.GroundCount) B.Ground /= B.GroundCount;
            else Missing.Add(I);
        }
        for (int32 Step=0; Step<12 && !Missing.IsEmpty(); ++Step)
        {
            int32 Filled = 0;
            for (int32 I : Missing)
            {
                float Sum = 0;
                int32 N = 0;
                Around(I,1,[&](int32 J){
                    if (Bins[J].GroundCount>0) { Sum+=Bins[J].Ground; ++N; }
                });
                if (N)
                {
                    Bins[I].Ground=Sum/N;
                    Bins[I].GroundCount=-1;
                    ++Filled;
                }
            }
            if (!Filled) break;
            Missing.RemoveAll([&](int32 I){
                if (!Bins[I].GroundCount) return false;
                Bins[I].GroundCount=1;
                return true;
            });
        }
        for (int32 I=0; I<Input.Num(); ++I)
        {
            const FSample& P = Input[I];
            if (!IsLeaf(P)) continue;
            ++Measured;
            FBin& B = Bins[Index(P.North,P.East)];
            const float H = P.Up-B.Ground;
            if (!B.GroundCount || H<.65f || H>58.f) continue;
            ++B.Returns;
            if (H>B.Top) { B.Top=H; B.Tip=I; }
        }
    }

    void FindCrowns(const TArray<FSample>& Input)
    {
        TArray<int32> Peaks;
        for (int32 I=0; I<Bins.Num(); ++I)
        {
            FBin& B = Bins[I];
            if (!B.Returns) continue;
            // Approximate sun exposure from nearby higher tops. The daylight
            // in the flight level shines from the south-east.
            for (int32 D : {1,2,4})
            {
                const int32 J = I-Grid*D+(D+1)/2;
                if (J>=0 && J%Grid>=I%Grid && Bins[J].Returns &&
                    Bins[J].Top+Bins[J].Ground > B.Top+B.Ground+D*1.9f)
                { B.Light=.68f; break; }
            }
            if (B.Top<4.2f) continue;
            int32 Count = 0, Neighbours = 0;
            float Total = 0;
            Around(I,1,[&](int32 J){
                if (Bins[J].Top>B.Top*.43f)
                { Count+=Bins[J].Returns; Total+=Bins[J].Top; ++Neighbours; }
            });
            if (Count<10 || Neighbours<3) continue;
            B.Score=.62f*B.Top+.38f*Total/Neighbours;
            Peaks.Add(I);
        }
        Peaks.Sort([&](int32 A,int32 B){return Bins[A].Score>Bins[B].Score;});
        for (int32 I : Peaks)
        {
            const FBin& B = Bins[I];
            if (B.Owner!=INDEX_NONE && B.Distance<1.04f) continue;
            bool Higher = false;
            Around(I,1,[&](int32 J){ Higher |= Bins[J].Score>B.Score; });
            if (Higher) continue;
            const FSample& Tip = Input[B.Tip];
            FVector3f Hue = LeafColour(Tip.North,Tip.East,Palette(Tip,FVector3f(76,106,55)));
            const float Warm=Range(-14.f,15.f);
            Hue += FVector3f(Warm, Range(-7.f,8.f),-Warm*.36f);
            const float Radius = FMath::Clamp(1.15f+.26f*B.Top,2.4f,7.f);
            const int32 T = Trees.Add(FTree{{Tip.North,Tip.East,B.Ground},Hue,B.Top,Radius});
            const int32 Extent = FMath::CeilToInt(Radius/Cell);
            Around(I,Extent,[&](int32 J){
                const float DN=(J/Grid-I/Grid)*Cell, DE=(J%Grid-I%Grid)*Cell;
                const float D=(DN*DN+DE*DE)/(Radius*Radius);
                if (D<Bins[J].Distance) { Bins[J].Distance=D; Bins[J].Owner=T; }
            });
            if (Trees.Num()>=700) break;
        }
    }

    void Dot(const FVector3f& P, const FVector3f& RGB, uint8 Category)
    {
        auto Channel=[](float V){return uint8(FMath::Clamp(V,0.f,255.f));};
        Out.Emplace(P*100.f,Channel(RGB.X),Channel(RGB.Y),Channel(RGB.Z),uint8(255),Category);
    }

    void Stems(int32 Budget)
    {
        if (Trees.IsEmpty()) return;
        const int32 PerTree = FMath::Min(250,Budget/Trees.Num());
        if (PerTree<28) return;
        for (const FTree& T : Trees)
        {
            const float Lean=Range(-.32f,.32f);
            const float Azimuth=Range(0.f,6.283185f);
            const float Radius=FMath::Clamp(.012f*T.Height,.055f,.23f);
            const FVector3f Bark=FVector3f(86,68,49)*Range(.67f,1.05f);
            const int32 Stem = FMath::Min(52,PerTree/3);
            for (int32 I=0; I<Stem; ++I)
            {
                const float U=float(I)/Stem;
                const float R=Radius*(1.f-.65f*U);
                const FVector3f P(R*FMath::Cos(I*2.4f)+Lean*U,R*FMath::Sin(I*2.4f),-.45f+U*(.45f+.66f*T.Height));
                Dot(T.Base+P,Bark*Range(.66f,1.14f),3);
            }
            for (int32 Branch=0; Branch<3; ++Branch)
            {
                const float A=Azimuth+Branch*2.0944f;
                const float Start=Range(.22f,.43f);
                const int32 Steps=Stem/4;
                for (int32 I=0; I<Steps; ++I)
                {
                    const float U=float(I)/Steps;
                    const float R=.57f*T.Radius*U;
                    Dot(T.Base+FVector3f(Lean*.45f+R*FMath::Cos(A),R*FMath::Sin(A),
                        (Start+.29f*U)*T.Height),Bark*Range(.72f,1.1f),3);
                }
            }
            // Fill the interior under the measured treetop in separate lobes.
            // Sparse street trees need this more than a continuous forest.
            const int32 Leaves=PerTree-Stem-3*(Stem/4);
            const float Sun=Bins[Index(T.Base.X,T.Base.Y)].Light;
            for (int32 I=0; I<Leaves; ++I)
            {
                const int32 Lobe=I%5;
                const float A=Azimuth+Lobe*2.0944f;
                const float Offset=Lobe<3 ? .38f : .07f;
                const float Height=Lobe<3 ? .62f+.047f*Lobe : .82f;
                const FVector3f D=FVector3f(Random.VRand())*Range(.23f,1.f);
                const float N=(FMath::Cos(A)*Offset+D.X*.38f)*T.Radius;
                const float E=(FMath::Sin(A)*Offset+D.Y*.38f)*T.Radius;
                const float Z=Height+D.Z*.18f;
                const float Shade=(.45f+.66f*Z+.16f*(E-N)/T.Radius)*Sun*Range(.81f,1.05f);
                Dot(T.Base+FVector3f(N,E,Z*T.Height),T.Hue*Shade,3);
            }
        }
    }

public:
    int32 Measured=0, PhotoSamples=0, Bushes=0, Trunks=0;
    FVegetation(const TArray<uint8>& BGRA, int32 Width, const FIntVector& Key,
                TArray<FLidarPointCloudPoint>& Points, bool Dense=true)
        : Limit(Dense ? 240000 : 54000), Image(BGRA), Size(Width),
          Random(int32(HashCombine(GetTypeHash(Key.X),GetTypeHash(Key.Y)))), Out(Points) {}

    void Build(const TArray<FSample>& Input)
    {
        if (!Input.ContainsByPredicate(IsLeaf)) return;
        GroundAndHeights(Input);
        FindCrowns(Input);
        Trunks=Trees.Num();
        Out.Reserve(FMath::Min(Limit,Measured*3+Trunks*250));
        if (Limit<Measured)
        {
            // Thin actual returns uniformly. Avoid generating thousands of
            // interior points only to discard them in the octree.
            // A sparse canopy still needs stems to anchor it to the ground.
            Stems(Limit/3);
            const int32 LeafBudget=Limit-Out.Num();
            int32 Phase=0;
            for (const FSample& P : Input)
            {
                if (!IsLeaf(P)) continue;
                Phase+=LeafBudget;
                if (Phase<Measured) continue;
                Phase-=Measured;
                const FBin& B=Bins[Index(P.North,P.East)];
                const FTree* T=B.Owner==INDEX_NONE ? nullptr : &Trees[B.Owner];
                const FVector3f Hue=T ? T->Hue : FVector3f(76,106,55);
                const float H=B.GroundCount ? FMath::Clamp((P.Up-B.Ground)/FMath::Max(1.f,B.Top),0.f,1.f) : .7f;
                const FVector3f Color=FMath::Lerp(LeafColour(P.North,P.East,Palette(P,Hue),true),Hue,.35f);
                Dot(FVector3f(P.North,P.East,P.Up),Color*(B.Light*(.60f+.51f*H)*Range(.84f,1.12f)),P.Class&127);
            }
            return;
        }
        Stems(FMath::Min(101000,(Limit-Measured)*4/5));
        // Add small leaf clusters beside real returns. Do not scatter points
        // across empty ground, and leave the clear stem under a high crown.
        const float Extra=FMath::Clamp(float(Limit-Measured-Out.Num())/FMath::Max(1,Measured),0.f,2.f);
        int32 Processed=0;
        for (const FSample& P : Input)
        {
            if (!IsLeaf(P)) continue;
            ++Processed;
            const FBin& B = Bins[Index(P.North,P.East)];
            const float H=P.Up-B.Ground;
            const FTree* Tree=B.Owner==INDEX_NONE ? nullptr : &Trees[B.Owner];
            const bool Bush=B.GroundCount && H<=3.7f && B.Top<4.2f;
            if (B.GroundCount && (H<.65f || H>58.f || (Bush && B.Returns<2))) continue;
            if (Bush) ++Bushes;
            const FVector3f Fallback = Tree ? Tree->Hue : Bush ? FVector3f(91,119,60) : FVector3f(72,101,54);
            FVector3f RGB = LeafColour(P.North,P.East,Palette(P,Fallback),true);
            if (Tree) RGB = FMath::Lerp(RGB,Tree->Hue,.38f);
            if (Bush) RGB *= FVector3f(1.07f,1.06f,.97f);
            const float Top = Tree && !Bush ? FMath::Max(B.Top,Tree->Height) : FMath::Max(B.Top,1.f);
            const float Height = B.GroundCount ? FMath::Clamp(H/Top,0.f,1.f) : .7f;
            float Sun = B.Light*(.59f+.55f*Height);
            if (Tree && !Bush)
            {
                const float Facing=(Tree->Base.X-P.North)*.86f+(P.East-Tree->Base.Y)*.5f;
                Sun *= 1.f+.21f*FMath::Clamp(Facing/Tree->Radius,-1.f,1.f);
            }
            const FVector3f Sample(P.North,P.East,P.Up);
            Dot(Sample,RGB*(Sun*Range(.84f,1.16f)),P.Class&127);
            const int32 Count = FMath::FloorToInt(Extra+Random.FRand());
            for (int32 I=0; I<Count && Out.Num()<Limit-(Measured-Processed); ++I)
            {
                const float Spread=Bush ? .34f : .52f;
                FVector3f Offset(Range(-Spread,Spread),Range(-Spread,Spread),Range(-.65f,.14f));
                if (Bush) Offset.Z=Range(-H*.83f,.08f);
                else if (Tree && Height>.72f) Offset.Z-=Range(0.f,FMath::Min(2.4f,Tree->Height*.16f));
                Dot(Sample+Offset,RGB*(Sun*Range(.69f,1.07f)),P.Class&127);
            }
        }
    }
};
}
