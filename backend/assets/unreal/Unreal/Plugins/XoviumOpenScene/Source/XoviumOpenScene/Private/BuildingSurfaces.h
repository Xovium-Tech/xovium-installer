#pragma once

#include "CoreMinimal.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Misc/FileHelper.h"

namespace OpenScene
{
// Each side of an extrusion consists of two triangles with the same horizontal
// span. Fit whole window bays to that span, including on oblique courtyard walls.
struct FBuilding
{
    int32 End = 0;
    uint32 Seed = 0;
    int32 Floors = 0;
    double Height = 0;
    FString Use, Subtype, RoofShape, WallHex, RoofHex;

    static TArray<FBuilding> Describe(const FString& Path, int32 Count)
    {
        FString Text;
        TSharedPtr<FJsonObject> Document;
        const TArray<TSharedPtr<FJsonValue>>* Rows = nullptr;
        if (!FFileHelper::LoadFileToString(Text, *Path) ||
            !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Document) ||
            !Document.IsValid() || !Document->TryGetArrayField(TEXT("buildings"), Rows)) return {};
        TArray<FBuilding> Result;
        int32 Last = 0;
        for (const auto& Row : *Rows)
        {
            if (!Row.IsValid() || Row->Type != EJson::Object) return {};
            const auto& Obj = Row->AsObject();
            int32 Tris = 0;
            FString Id;
            if (!Obj->TryGetNumberField(TEXT("triangles"), Tris) || Tris < 1 ||
                Tris > (Count - Last)/3 || !Obj->TryGetStringField(TEXT("id"), Id)) return {};
            FBuilding& B = Result.AddDefaulted_GetRef();
            Last += Tris * 3;
            B.End = Last;
            B.Seed = FCrc::StrCrc32(*Id);
            Obj->TryGetNumberField(TEXT("num_floors"), B.Floors);
            Obj->TryGetNumberField(TEXT("height_m"), B.Height);
            Obj->TryGetStringField(TEXT("class"), B.Use);
            Obj->TryGetStringField(TEXT("subtype"), B.Subtype);
            Obj->TryGetStringField(TEXT("roof_shape"), B.RoofShape);
            Obj->TryGetStringField(TEXT("facade_color"), B.WallHex);
            Obj->TryGetStringField(TEXT("roof_color"), B.RoofHex);
        }
        if (Last != Count) return {};
        return Result;
    }
};

struct FBuildingSurfaces
{
    TArray<FVector2D> PhotoUV, DetailUV, Dimensions, Style;
    TArray<FColor> Colors;

    // Vertex colours in procedural meshes are linear UNorm, while the
    // Overture #rrggbb strings and this palette are in sRGB.
    static FColor Tint(const FString& Hex, FColor Default)
    {
        const FColor RGB = Hex.Len() == 7 && Hex.StartsWith(TEXT("#")) ? FColor::FromHex(Hex) : Default;
        return FLinearColor::FromSRGBColor(RGB).ToFColor(false);
    }

    void Build(const FString& Path, const TArray<FVector3f>& Points, const TArray<FVector>& Normals)
    {
        auto Buildings = FBuilding::Describe(Path + TEXT(".json"), Points.Num());
        if (Buildings.IsEmpty())
        {
            // A legacy or missing sidecar must never remove collision geometry.
            Buildings.AddDefaulted_GetRef().End = Points.Num();
        }
        PhotoUV.Reserve(Points.Num());
        DetailUV.Reserve(Points.Num());
        Dimensions.Reserve(Points.Num());
        Style.Reserve(Points.Num());
        Colors.Reserve(Points.Num());
        int32 Start = 0;
        for (const auto& B : Buildings)
        {
            AddBuilding(B, Start, Points, Normals);
            Start = B.End;
        }
    }

    void AddBuilding(const FBuilding& B, int32 Start, const TArray<FVector3f>& Points,
                     const TArray<FVector>& Normals)
    {
        double Base = Points[Start].Z, Top = Base, Longest = 0.;
        FVector2D Axis(1.,0.);
        for (int32 I=Start; I<B.End; ++I)
        {
            Base = FMath::Min(Base, double(Points[I].Z));
            Top = FMath::Max(Top, double(Points[I].Z));
            if (FMath::Abs(Normals[I].Z) > .5) continue;
            const auto D = Points[I] - Points[I%3 == 2 ? I-2 : I+1];
            const FVector2D Edge(D.X, D.Y);
            if (Edge.SizeSquared() > Longest)
            {
                Longest = Edge.SizeSquared();
                Axis = Edge.GetSafeNormal();
            }
        }
        auto Project = [&Axis](const FVector3f& P) {
            return FVector2D(P.X*Axis.X + P.Y*Axis.Y, P.Y*Axis.X - P.X*Axis.Y);
        };
        FBox2D Box(ForceInit);
        for (int32 I=Start; I<B.End; ++I) Box += Project(Points[I]);
        const FVector2D Span = Box.GetSize();
        const double Height = FMath::Max(.5, FMath::Min(Top-Base, B.Height > 0 ? B.Height : Top-Base));
        const double Seed = (B.Seed % 997u + .5)/997.;
        const bool Utility = B.Use == TEXT("garage") || B.Use == TEXT("garages") ||
            B.Use == TEXT("shed") || B.Use == TEXT("roof") || B.Use == TEXT("carport") ||
            (Span.X*Span.Y < 44. && Height < 6.5);
        const bool Depot = B.Subtype == TEXT("industrial") || B.Use == TEXT("warehouse") ||
            B.Use == TEXT("factory") || B.Use == TEXT("industrial");
        const bool Office = B.Use == TEXT("office") || B.Use == TEXT("commercial") ||
            B.Use == TEXT("university") || B.Subtype == TEXT("commercial") ||
            (B.Use.IsEmpty() && (Height > 23. || (Span.X > 38. && Seed > .55)));
        const int32 Type = Utility ? 3 : Depot ? 2 : Office ? 1 : 0;
        const int32 Floors = (Utility || Depot) ? 1 :
            (B.Floors > 0 && B.Floors <= 200 && Height/B.Floors >= 1.8 && Height/B.Floors < 6.
                ? B.Floors : FMath::Max(1, FMath::RoundToInt(Height/(Office ? 3.6 : 3.05))));
        const bool Tile = !B.RoofShape.IsEmpty() ? (B.RoofShape == TEXT("hipped") ||
            B.RoofShape == TEXT("gabled") || B.RoofShape == TEXT("half-hipped") ||
            B.RoofShape == TEXT("pyramidal")) : (Type==0 && Height < 16. && Span.X < 35. && Seed < .58);
        static const FColor Plaster[] = {
            {218,211,194}, {193,181,160}, {225,218,204}, {171,174,168}, {207,190,166},
            {211,200,189}, {181,151,131}, {199,202,198}, {200,182,154}, {229,225,212}};
        static const FColor Clay[] = {{152,84,59},{157,100,72},{117,75,63},{115,98,86},{132,66,47}};
        static const FColor Flat[] = {{127,124,115},{149,145,135},{103,107,105},{153,151,143},{114,112,106}};
        const int32 RoofIndex = (B.Seed >> 12) % UE_ARRAY_COUNT(Flat);
        const FColor Wall = Tint(B.WallHex, Plaster[(B.Seed >> 6) % UE_ARRAY_COUNT(Plaster)]);
        const FColor Roof = Tint(B.RoofHex, Tile ? Clay[RoofIndex] : Flat[RoofIndex]);
        for (int32 I=Start; I<B.End; I+=3)
        {
            const FVector& N = Normals[I];
            const bool Horizontal = FMath::Abs(N.Z) > .5;
            auto Along = [&N](const FVector3f& P) {return N.Y*P.X - N.X*P.Y;};
            const double A = Along(Points[I]), C = Along(Points[I+1]), D = Along(Points[I+2]);
            const double Low = FMath::Min3(A,C,D), Width = FMath::Max3(A,C,D)-Low;
            const int32 Bays = Width < 1.7 ? 0 : FMath::Max(1,FMath::RoundToInt(Width /
                (Office ? 2.45 : (Depot || Utility) ? 4.8 : 2.65 + .85*Seed)));
            for (int32 J=I; J<I+3; ++J)
            {
                const auto& P = Points[J];
                PhotoUV.Emplace(.5 + P.Y/512., .5 - P.X/512.);
                if (Horizontal)
                {
                    DetailUV.Add(Project(P)-Box.Min);
                    Dimensions.Emplace(Span.X, -FMath::Max(.01, Span.Y));
                    Style.Emplace(Seed, Tile ? 1. : 0.);
                    Colors.Add(Roof);
                }
                else
                {
                    DetailUV.Emplace((Along(P)-Low)*Bays/FMath::Max(Width,.01),
                                     Floors*(1. + (P.Z-Top)/Height));
                    Dimensions.Emplace(Bays,Floors);
                    Style.Emplace(Seed,Type);
                    Colors.Add(Wall);
                }
            }
        }
    }
};
}
