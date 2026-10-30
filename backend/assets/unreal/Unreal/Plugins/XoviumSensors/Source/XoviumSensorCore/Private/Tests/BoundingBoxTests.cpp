#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorBoundingBoxTypes.h"
namespace
{
FSensorBoxGeometry Cube(int32 Token,const FString& Key,int32 Class,FVector Center,FVector Size=FVector(1),FQuat Q=FQuat::Identity)
{
    FSensorBoxGeometry G;G.Object.ObjectKey=Key;G.Object.ClassId=Class;G.Object.InstanceId=1;G.Object.CaptureToken=Token;G.PrimitiveToken=Token;G.bGeometryAvailable=true;G.BoundsCenterFrdM=Center;G.BoundsSizeM=Size;G.BoundsBoxToSensorFrd=Q;
    for(int32 I=0;I<8;++I)G.VerticesFrdM.Add(Center+Q.RotateVector(Size*FVector(I&1?.5:-.5,I&2?.5:-.5,I&4?.5:-.5)));
    G.TriangleIndices={0,2,6,0,6,4,1,5,7,1,7,3,0,4,5,0,5,1,2,3,7,2,7,6,0,1,3,0,3,2,4,6,7,4,7,5};return G;
}
FCameraCalibration Calibration(){FCameraCalibration K;K.Effective.Fx=K.Effective.Fy=32/FMath::Tan(UE_DOUBLE_PI/6);K.Effective.Cx=32;K.Effective.Cy=24;return K;}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBoundingBoxGeometry,"Xovium.Sensors.BoundingBoxGeometry",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumBoundingBoxGeometry::RunTest(const FString&)
{
    const auto K=Calibration();FBoundingBoxConfiguration C;TArray<int32> Tokens;Tokens.Init(0,64*48);Tokens[12*64+10]=1;Tokens[13*64+12]=1;Tokens[14*64+16]=2;
    TArray<FSensorBoxGeometry> Geometry{Cube(1,TEXT("back"),1,FVector(4,-1,0)),Cube(2,TEXT("front"),2,FVector(2,0,0)),Cube(3,TEXT("occluded"),3,FVector(5,0,0))};FBoundingBoxMeasurement M;FString E;
    TestTrue(TEXT("Visible bounds derive from actual pixels"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,Geometry,M,E));TestEqual(TEXT("Fully occluded primitive absent"),M.Boxes.Num(),2);if(M.Boxes.Num()!=2)return false;
    TestTrue(TEXT("Inclusive pixel extrema"),M.Boxes[0].MinPixel==FVector2D(10,12)&&M.Boxes[0].MaxPixel==FVector2D(12,13));TestTrue(TEXT("One pixel has zero extent, remains a detection"),M.Boxes[1].MinPixel==M.Boxes[1].MaxPixel);
    C.Mode=ESensorBoundingBoxMode::Full2D;TestTrue(TEXT("Full mesh projection succeeds"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,Geometry,M,E));TestTrue(TEXT("Actual Gazebo front projected minimum"),M.Boxes[1].MinPixel.Equals(FVector2D(13.5247879,5.5247936),.0001));TestTrue(TEXT("Actual Gazebo front projected maximum"),M.Boxes[1].MaxPixel.Equals(FVector2D(50.4752121,42.4752178),.0001));
    C.Mode=ESensorBoundingBoxMode::Oriented3D;TestTrue(TEXT("Native single mesh oriented box"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,Geometry,M,E));TestTrue(TEXT("FRD centre/size/orientation"),M.Boxes[0].CenterFrdM==FVector(4,-1,0)&&M.Boxes[0].SizeM==FVector(1)&&M.Boxes[0].BoxToSensorFrd.Equals(FQuat::Identity));TestTrue(TEXT("Actual Gazebo camera view quaternion converts to identity FRD"),XoviumSensors::OgreBoxRotationToFrd(FQuat(.5,-.5,-.5,-.5)).Equals(FQuat::Identity));TestTrue(TEXT("Ogre view position converts to FRD"),XoviumSensors::OgreViewToFrd(FVector(-1,0,-4))==FVector(4,-1,0));
    auto Part=Cube(4,TEXT("unused"),1,FVector(4,1.2,-.3),FVector(.5,.7,.8));Part.Object=Geometry[0].Object;Geometry.Add(Part);Tokens[15*64+20]=4;
    TestTrue(TEXT("Multiple visible primitives grouped by object identity"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,Geometry,M,E));const auto& Group=M.Boxes[0];TestTrue(TEXT("Actual-source PCA centroid"),Group.CenterFrdM.Equals(XoviumSensors::OgreViewToFrd(FVector(.01930298,.14114203,-4.00000047)),.0001));TestTrue(TEXT("Actual-source PCA dimensions"),Group.SizeM.Equals(FVector(1.00000023,1.12770992,3.18576764),.0001));
    for(const auto& G:Geometry)if(G.Object.ObjectKey==TEXT("back"))for(const auto& P:G.VerticesFrdM){const auto Local=Group.BoxToSensorFrd.UnrotateVector(P-Group.CenterFrdM).GetAbs();TestTrue(TEXT("Grouped oriented box contains actual mesh vertices"),Local.X<=Group.SizeM.X/2+.00001&&Local.Y<=Group.SizeM.Y/2+.00001&&Local.Z<=Group.SizeM.Z/2+.00001);}
    Tokens[15*64+20]=0;TestTrue(TEXT("Occluded grouped primitive is excluded"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,Geometry,M,E));TestTrue(TEXT("Hidden part does not inflate 3D bounds"),M.Boxes[0].SizeM==FVector(1));
    C.Mode=ESensorBoundingBoxMode::Full2D;Geometry[1]=Cube(2,TEXT("front"),2,FVector(.3,0,0),FVector(1,2,2));TestTrue(TEXT("Near-crossing viewport-spanning mesh clips safely"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,Geometry,M,E));TestTrue(TEXT("Whole viewport retained, correcting upstream full-box culling"),M.Boxes[1].MinPixel==FVector2D(0,0)&&M.Boxes[1].MaxPixel==FVector2D(63,47));
    M.Rgb8.Init(17,64*48*3);TestTrue(TEXT("Clipped full-box image overlay"),XoviumSensors::DrawBoundingBoxes(M,.1));TestTrue(TEXT("Green overlay touches boundary safely"),M.Rgb8[0]==0&&M.Rgb8[1]==255&&M.Rgb8[2]==0&&M.bHasOverlay);TestEqual(TEXT("Interior RGB preserved"),M.Rgb8[(24*64+32)*3],uint8(17));
    C.Mode=ESensorBoundingBoxMode::Oriented3D;XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,Geometry,M,E);M.Rgb8.Init(17,64*48*3);TestTrue(TEXT("3D near clipping and image edge clipping are bounded"),XoviumSensors::DrawBoundingBoxes(M,.1));return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBoundingBoxValidation,"Xovium.Sensors.BoundingBoxValidation",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumBoundingBoxValidation::RunTest(const FString&)
{
    const auto K=Calibration();FBoundingBoxConfiguration C;TArray<int32> Tokens;Tokens.Init(0,64*48);Tokens[0]=1;Tokens[1]=2;TArray<FSensorBoxGeometry> G{Cube(1,TEXT("zero"),0,FVector(2,0,0)),Cube(2,TEXT("background"),255,FVector(4,0,0))};FBoundingBoxMeasurement M;FString E;
    TestTrue(TEXT("Source class zero is a label, 255 background"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,G,M,E));TestTrue(TEXT("Only class zero detected"),M.Boxes.Num()==1&&M.Boxes[0].Object.ClassId==0);
    C.MinimumVisiblePixels=2;TestTrue(TEXT("Minimum-pixel filter"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,G,M,E)&&M.Boxes.IsEmpty());C.MinimumVisiblePixels=1;C.Classes={1};TestTrue(TEXT("Class allowlist"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,G,M,E)&&M.Boxes.IsEmpty());C.Classes={255};TestFalse(TEXT("Background may not enter allowlist"),C.Validate(E));C.Classes={1,1};TestFalse(TEXT("Duplicate class filters reject"),C.Validate(E));C.Classes.Reset();
    Tokens[2]=99;M.TimeUs=123;TestFalse(TEXT("Unknown tokens reject entire frame"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,G,M,E));TestEqual(TEXT("Failure leaves caller output untouched"),M.TimeUs,int64(123));Tokens[2]=0;
    C.Mode=ESensorBoundingBoxMode::Full2D;G[0].bGeometryAvailable=false;TestFalse(TEXT("Visible unsupported geometry fails with diagnostic"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,G,M,E));Tokens[0]=0;TestTrue(TEXT("Hidden unsupported geometry does not break frame"),XoviumSensors::CalculateBoundingBoxes(C,K,64,48,.1,Tokens,G,M,E));
    M.Rgb8.Init(0,1);TestFalse(TEXT("Truncated RGB frame rejects"),M.Validate());TestFalse(TEXT("Invalid overlay cannot access truncated image"),XoviumSensors::DrawBoundingBoxes(M,.1));C.bPublishImage=false;TestFalse(TEXT("Cannot request overlay without image"),C.Validate(E));C.bDrawBoxes=false;TestTrue(TEXT("Detection-only mode supported"),C.Validate(E));return true;
}
#endif
