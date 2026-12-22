#include "SceneLOD.h"
#include "RoadTiles.h"

#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FOpenSceneLODTest, "Xovium.OpenScene.LOD",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FOpenSceneLODTest::RunTest(const FString&)
{
    using namespace OpenScene;
    TestEqual(TEXT("One view for four flight steps"), ViewStride(250,62.5f),4);
    TestEqual(TEXT("Same view rate with substeps"), ViewStride(1000,62.5f),16);
    TestEqual(TEXT("No presentation pacing"), ViewStride(250,0.f),1);
    TestEqual(TEXT("No extra frames"), ViewStride(250,400.f),1);
    FViewPacer Pacer;
    double Now=1.;
    int32 Draws=0;
    for (int32 I=0; I<250; ++I)
    {
        Now+=.004;
        const bool bCapture=I%60==1;
        const bool bDraw=Pacer.Advance(250,4,true,Now,bCapture);
        if (bDraw) ++Draws;
        if (bCapture) TestTrue(TEXT("Capture is always drawn"),bDraw);
    }
    TestTrue(TEXT("Regular captures share presentation slots"),Draws>=62 && Draws<=64);
    TestEqual(TEXT("Normal rate in sync"),Pacer.Stride,4);
    for (int32 I=0; I<130; ++I) Pacer.Advance(250,4,true,Now+=.0055,false);
    TestEqual(TEXT("Bounded response to sustained lag"),Pacer.Stride,8);
    for (int32 I=0; I<80; ++I) Pacer.Advance(250,4,true,Now+=.002,false);
    TestEqual(TEXT("No abrupt change on catch-up"),Pacer.Stride,8);
    // Occasional capture delays followed by catch-up should neither
    // postpone recovery indefinitely nor trigger repeated slowdowns.
    for (int32 I=0; I<900; ++I)
    {
        const int32 Slot=I%60;
        const double Delta=Slot==1 ? .024 : (Slot>=2 && Slot<=11 ? .002 : .004);
        Pacer.Advance(250,4,true,Now+=Delta,Slot==0);
        if (I==600) TestEqual(TEXT("Recover while recording"),Pacer.Stride,4);
    }
    TestEqual(TEXT("Remain at target through isolated delays"),Pacer.Stride,4);
    // Clock startup can reset the deadline without any faster catch-up ticks.
    Pacer.Advance(250,4,true,Now+=.18,false);
    for (int32 I=0; I<2200; ++I) Pacer.Advance(250,4,true,Now+=.004,false);
    TestEqual(TEXT("Recover after startup at exactly real time"),Pacer.Stride,4);
    for (int32 I=0; I<80; ++I) Pacer.Advance(250,4,false,Now+=.006,false);
    TestEqual(TEXT("Respect fixed cadence"),Pacer.Stride,4);
    TestTrue(TEXT("Change to unrestricted drawing"),Pacer.Advance(250,1,true,Now+.004,false));
    constexpr double Radius=2483.55;
    int32 Count=0;
    for (int32 X=-8; X<=8; ++X)
        for (int32 Y=-8; Y<=8; ++Y)
            if (InRange(X,Y,Radius)) ++Count;
    TestEqual(TEXT("Zürich coverage matches worker"),Count,177);
    TestTrue(TEXT("Edge in view"),InRange(-7,0,Radius));
    TestFalse(TEXT("Beyond radius"),InRange(8,0,Radius));
    TestFalse(TEXT("Trim square corners"),InRange(6,-6,Radius));
    TestEqual(TEXT("Upper range guard"),SceneRadius(17000.),15000.);
    TestEqual(TEXT("Match normalized minimum"),SceneRadius(100.),1000.);
    TestTrue(TEXT("Wide scenes limit distant blocks"),BlockBudget(Radius)>BlockBudget(15000.));
    TestEqual(TEXT("Maximum range geometry budget"),BlockBudget(15000.),18);
    const FIntPoint Cell(0,0);
    TestTrue(TEXT("Promote before crossing"),DenseCanopy(Cell,FVector(26500,0,0),false));
    TestTrue(TEXT("Hold previous density"),DenseCanopy(Cell,FVector(31000,0,0),true));
    TestFalse(TEXT("Avoid toggling"),DenseCanopy(Cell,FVector(31000,0,0),false));
    TestFalse(TEXT("Release far cell"),DenseCanopy(Cell,FVector(-35000,0,0),true));
    FProxyMesh M;
    FProxyRecord Record{0,0,4,36,6,2,3,.8f};
    TestTrue(TEXT("Record accepted"),Record.Valid());
    M.Block(Record);
    TestEqual(TEXT("Block triangles"),M.Indices.Num(),30);
    M.Crown(Record,1.f);
    TestEqual(TEXT("Additional canopy triangles"),M.Indices.Num(),30+48);
    TestEqual(TEXT("Colour for each vertex"),M.Vertices.Num(),M.Colors.Num());
    for (int32 I:M.Indices) if (!M.Vertices.IsValidIndex(I)) return false;
    Record.Top=Record.Bottom;
    TestFalse(TEXT("Reject empty height"),Record.Valid());
    FRoadVertex Road{0,0,9,1,1,3,2};
    TestTrue(TEXT("Raised deck vertex"),Road.Valid());
    Road.Kind=9;
    TestFalse(TEXT("Reject unknown surface type"),Road.Valid());
    TestEqual(TEXT("Northwest deck photo orientation"),FRoadTile::Swatch(128.,-128.),FVector2D(.25,.25));
    return true;
}
#endif
