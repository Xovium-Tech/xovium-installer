#include "Vegetation.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FOpenSceneCanopyTest, "Xovium.OpenScene.Vegetation",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FOpenSceneCanopyTest::RunTest(const FString&)
{
    using namespace OpenScene;
    const FIntVector Key(-2,1,1);
    // A tall crown and a shrub on a hillside. Both share the same LAS class.
    TArray<FSample> Survey;
    for (int32 N=-1; N<=1; ++N)
        for (int32 E=-1; E<=1; ++E)
        {
            const float X=1.f+2*N, Y=1.f+2*E, Base=20.f+.4f*N;
            Survey.Add({X,Y,Base,128,128,128,2});
            for (int32 I=0; I<5; ++I)
                Survey.Add({X,Y+.03f*I,Base+12.f-N*N-E*E-.09f*I,70,114,55,3});
        }
    Survey.Add({21.f,21.f,50.f,128,128,128,2});
    for (int32 I=0; I<6; ++I) Survey.Add({21.f,21.f,51.f+.06f*I,70,114,55,3});
    TArray<uint8> Clear, Image;
    Image.SetNumZeroed(4*128*128);
    // The north-east shrub is in the top-right quadrant. Supply only that patch.
    const int32 Offset = 4*(58*128+69);
    Image[Offset]=54; Image[Offset+1]=146; Image[Offset+2]=148; Image[Offset+3]=255;
    TArray<FLidarPointCloudPoint> Plain, Coloured, Repeat;
    FVegetation A(Clear,128,Key,Plain), B(Image,128,Key,Coloured), C(Image,128,Key,Repeat);
    A.Build(Survey); B.Build(Survey); C.Build(Survey);
    TestEqual(TEXT("One peak above sloped ground"),B.Trunks,1);
    TestEqual(TEXT("Class 3 interpreted using local height"),B.Bushes,6);
    TestEqual(TEXT("Photograph covers the shrub only"),B.PhotoSamples,6);
    TestEqual(TEXT("No aerial coverage"),A.PhotoSamples,0);
    TestEqual(TEXT("Photo changes colours only"),Coloured.Num(),Plain.Num());
    TestEqual(TEXT("Reload has same size"),Coloured.Num(),Repeat.Num());
    if (Plain.IsEmpty() || Plain.Num()!=Coloured.Num() || Coloured.Num()!=Repeat.Num()) return false;
    bool Stable=true, Changed=false;
    for (int32 I=0; I<Plain.Num(); ++I)
    {
        Stable &= Plain[I].Location==Coloured[I].Location && Coloured[I].Location==Repeat[I].Location &&
            Coloured[I].Color==Repeat[I].Color;
        Changed |= Plain[I].Color!=Coloured[I].Color;
    }
    TestTrue(TEXT("Repeatable placement and colours"),Stable);
    TestTrue(TEXT("Leaf colours respond to the image"),Changed);
    TestTrue(TEXT("No hidden edits to source data"),Survey.Last().Green==114 && Survey.Num()==61);
    TArray<FLidarPointCloudPoint> Empty, Full;
    FVegetation(Clear,128,Key,Empty).Build({{1.f,1.f,50.f,80,80,80,6}});
    TestTrue(TEXT("No trees from synthetic buildings"),Empty.IsEmpty());
    TArray<FLidarPointCloudPoint> Estimated;
    FVegetation Generated(Clear,128,Key,Estimated);
    // The generator emits five returns per occupied bin. A single
    // low return is intentionally suppressed as survey noise.
    TArray<FSample> Shrub{{1.f,1.f,50.f,80,80,80,2}};
    for (int32 I=0; I<5; ++I) Shrub.Add({1.f,1.f,51.f+.06f*I,70,114,55,131});
    Generated.Build(Shrub);
    TestEqual(TEXT("A tagged satellite shrub is visible"),Generated.Bushes,5);
    TestFalse(TEXT("Generated canopy has coloured points"),Estimated.IsEmpty());
    Survey.Reserve(240000);
    while (Survey.Num()<240000) Survey.Add({21.f,21.f,51.f,70,114,55,3});
    FVegetation(Clear,128,Key,Full).Build(Survey);
    TestTrue(TEXT("Respect the flight point budget"),Full.Num()<=240000 && Full.Num()>0);
    TArray<FLidarPointCloudPoint> Adjacent;
    FVegetation(Clear,128,Key,Adjacent,false).Build(Survey);
    TestEqual(TEXT("Thin the neighbouring canopy"),Adjacent.Num(),54000);
    TestEqual(TEXT("LOD retains the original survey"),Survey.Num(),240000);
    return true;
}
#endif
