#include "PX4Plane.h"
#include "SensorWorldSubsystem.h"
#include "ue_px4/rover_model.hpp"

#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Components/InputComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "GameFramework/SpringArmComponent.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformMisc.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "InputCoreTypes.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "PX4PostPhysicsComponent.h"
#include "SensorManagerComponent.h"
#include "PX4SensorRouterComponent.h"
#include "SensorManagerWidget.h"
#include "SimSensorComponent.h"
#include "GameFramework/PlayerController.h"
#include "Blueprint/WidgetLayoutLibrary.h"
#include "UObject/ConstructorHelpers.h"

DEFINE_LOG_CATEGORY_STATIC(LogPX4Plane, Log, All);

namespace
{
ue_px4::Vec3 PolarToNed(const FVector& Value, double Scale = 0.01)
{
    return {Value.X * Scale, Value.Y * Scale, -Value.Z * Scale};
}

ue_px4::Vec3 AxialToFrd(const FVector& Value)
{
    return {-Value.X, -Value.Y, Value.Z};
}
}

APX4Plane::APX4Plane()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PrePhysics;
    AutoPossessPlayer = EAutoReceiveInput::Disabled;

    Body = CreateDefaultSubobject<UBoxComponent>(TEXT("ChaosAirframe"));
    RootComponent = Body;
    Body->SetMobility(EComponentMobility::Movable);
    Body->InitBoxExtent(FVector(70.0, 90.0, 12.0));
    Body->SetCollisionProfileName(TEXT("PhysicsActor"));
    Body->SetSimulatePhysics(false);
    Body->SetEnableGravity(true);
    Body->SetLinearDamping(0.0f);
    Body->SetAngularDamping(0.02f);
    Body->BodyInstance.bUseCCD = true;
    Body->BodyInstance.InertiaTensorScale = FVector(0.40, 0.48, 0.40);

    static ConstructorHelpers::FObjectFinder<UStaticMesh> Cube(
        TEXT("/Engine/BasicShapes/Cube.Cube"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> Sphere(
        TEXT("/Engine/BasicShapes/Sphere.Sphere"));
    AddVisual(TEXT("Fuselage"), Sphere.Object, FVector(0, 0, 2), FVector(1.45, 0.19, 0.20));
    AddVisual(TEXT("MainWing"), Cube.Object, FVector(0, 0, 8), FVector(0.30, 1.80, 0.035));
    AddVisual(TEXT("Tailplane"), Cube.Object, FVector(-56, 0, 12), FVector(0.17, 0.65, 0.025));
    AddVisual(TEXT("Fin"), Cube.Object, FVector(-57, 0, 24), FVector(0.22, 0.025, 0.30));
    AddVisual(TEXT("Propeller"), Cube.Object, FVector(74, 0, 2), FVector(0.025, 0.50, 0.028));
    AddVisual(TEXT("LeftSkid"), Sphere.Object, FVector(10, -25, -8), FVector(0.15, 0.07, 0.08));
    AddVisual(TEXT("RightSkid"), Sphere.Object, FVector(10, 25, -8), FVector(0.15, 0.07, 0.08));

    CameraArm = CreateDefaultSubobject<USpringArmComponent>(TEXT("FollowArm"));
    CameraArm->SetupAttachment(Body);
    CameraArm->TargetArmLength = 900.0f;
    CameraArm->SetRelativeRotation(FRotator(-14.0, 0.0, 0.0));
    CameraArm->bInheritPitch = false;
    CameraArm->bInheritRoll = false;
    CameraArm->bDoCollisionTest = false;
    CameraArm->bEnableCameraLag = false;
    Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("FollowCamera"));
    Camera->SetupAttachment(CameraArm, USpringArmComponent::SocketName);
    Camera->FieldOfView = 70.0f;
    SensorTick = CreateDefaultSubobject<UPX4PostPhysicsComponent>(TEXT("PX4Sensors"));
    SensorManager = CreateDefaultSubobject<USensorManagerComponent>(TEXT("XoviumSensors"));
    SensorRouter = CreateDefaultSubobject<UPX4SensorRouterComponent>(TEXT("PX4SensorRouting"));
}

UStaticMeshComponent* APX4Plane::AddVisual(const TCHAR* Name, UStaticMesh* Mesh,
    const FVector& Position, const FVector& Scale)
{
    UStaticMeshComponent* Visual = CreateDefaultSubobject<UStaticMeshComponent>(Name);
    Visual->SetupAttachment(Body);
    Visual->SetMobility(EComponentMobility::Movable);
    Visual->SetStaticMesh(Mesh);
    Visual->SetRelativeLocation(Position);
    Visual->SetRelativeScale3D(Scale);
    Visual->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Visuals.Add(Visual);
    return Visual;
}

void APX4Plane::BeginPlay()
{
    Super::BeginPlay();
    if (GetWorld()->WorldType == EWorldType::PIE)
    {
        UE_LOG(LogPX4Plane, Error, TEXT("PX4 simulation requires standalone -game; use scripts/run_unreal.sh."));
        SetActorTickEnabled(false);
        SensorTick->SetComponentTickEnabled(false);
        return;
    }

    FString Vehicle = TEXT("rc_cessna");
    FParse::Value(FCommandLine::Get(), TEXT("PX4Vehicle="), Vehicle);
    if (Vehicle != TEXT("rc_cessna") && Vehicle != TEXT("r1_rover"))
    {
        Fail(TEXT("PX4Vehicle must be rc_cessna or r1_rover.")); return;
    }
    bRover = Vehicle == TEXT("r1_rover");
    if (bRover) ConfigureRover();
    int32 Port = 4560;
    double Hz = 250.0;
    FParse::Value(FCommandLine::Get(), TEXT("PX4Port="), Port);
    FParse::Value(FCommandLine::Get(), TEXT("SimHz="), Hz);
    FParse::Value(FCommandLine::Get(), TEXT("SimSpeed="), Speed);
    FParse::Value(FCommandLine::Get(), TEXT("PX4Timeout="), ControlTimeout);
    FParse::Value(FCommandLine::Get(), TEXT("PX4StartupTimeout="), StartupTimeout);
    if (Port < 1024 || Port > 65535 || !FMath::IsFinite(Hz) || (Hz != 250 && Hz != 500 && Hz != 1000) ||
        !FMath::IsFinite(Speed) || Speed < 0 || !FMath::IsFinite(ControlTimeout) ||
        ControlTimeout <= 0 || !FMath::IsFinite(StartupTimeout) || StartupTimeout <= 0)
    {
        Fail(TEXT("Invalid PX4Port, SimHz (250, 500 or 1000), SimSpeed (>=0), or timeout (>0)."));
        return;
    }
    // PX4's rover controller publishes at 100 Hz and stays silent disarmed.
    // Keep its sensor clock advancing at real time instead of flight lockstep.
    if (bRover) Speed = 1.0;
    StepUs = static_cast<uint64>(FMath::RoundToDouble(1000000.0 / Hz));
    StepSeconds = static_cast<double>(StepUs) / 1000000.0;
    StepsPerFlightFrame = FlightStepUs / StepUs;
    if (!SensorManager->SetPhysicsRateHz(Hz)) { Fail(SensorManager->LastError); return; }
    SensorRouter->InitializeRouting(SensorManager);
    FApp::SetFixedDeltaTime(StepSeconds);
    FApp::SetUseFixedTimeStep(true);
    if (GEngine)
    {
        GEngine->bSmoothFrameRate = false;
    }
    if (IConsoleVariable* VSync = IConsoleManager::Get().FindConsoleVariable(TEXT("r.VSync")))
    {
        VSync->Set(0, ECVF_SetByCode);
    }
    if (IConsoleVariable* MaxFps = IConsoleManager::Get().FindConsoleVariable(TEXT("t.MaxFPS")))
    {
        MaxFps->Set(0.0f, ECVF_SetByCode);
    }

    if (IConsoleVariable* Idle = IConsoleManager::Get().FindConsoleVariable(TEXT("t.IdleWhenNotForeground")))
        Idle->Set(0, ECVF_SetByCode);
    GroundContactMaterial = NewObject<UPhysicalMaterial>(this);
    GroundContactMaterial->Friction = 0.02f;
    GroundContactMaterial->StaticFriction = 0.02f;
    GroundContactMaterial->Restitution = 0.0f;
    GroundContactMaterial->bOverrideFrictionCombineMode = true;
    GroundContactMaterial->FrictionCombineMode = EFrictionCombineMode::Min;
    Body->SetPhysMaterialOverride(GroundContactMaterial);
    Body->SetMassOverrideInKg(NAME_None, static_cast<float>(bRover ? ue_px4::rover_mass_kg : ue_px4::mass_kg), true);

    UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr,
        TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
    if (Base)
    {
        for (int32 Index = 0; Index < Visuals.Num(); ++Index)
        {
            UMaterialInstanceDynamic* Material = UMaterialInstanceDynamic::Create(Base, this);
            const FLinearColor Color = (Index == 1 || Index == 3)
                ? FLinearColor(0.03f, 0.22f, 0.75f) : FLinearColor(0.85f, 0.87f, 0.90f);
            Material->SetVectorParameterValue(TEXT("Color"), Color);
            Visuals[Index]->SetMaterial(0, Material);
        }
    }

    FString CameraScene;
    FParse::Value(FCommandLine::Get(), TEXT("PX4CameraScene="), CameraScene);
    FString CustomModel;
    if (FParse::Value(FCommandLine::Get(), TEXT("PX4Model="), CustomModel))
    {
        bool bAnimated = false;
        if (!bRover && !LoadAnimatedModel(CustomModel, CameraScene, bAnimated))
        { Fail(TEXT("Cannot load the selected model's animated parts. Regenerate its model cache.")); return; }
        if (!bAnimated)
        {
        UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, *CustomModel);
        if (!Mesh) { Fail(TEXT("Cannot load the selected aircraft static mesh.")); return; }
        for (const auto& Visual : Visuals) Visual->SetVisibility(false);
        auto* CustomVisual = NewObject<UStaticMeshComponent>(this, TEXT("CustomAircraftVisual"));
        AddInstanceComponent(CustomVisual);
        CustomVisual->SetupAttachment(Body);
        CustomVisual->SetMobility(EComponentMobility::Movable);
        CustomVisual->SetStaticMesh(Mesh);
        if (bRover)
            // Suspension settles about 15 cm above the contact surface.
            CustomVisual->SetRelativeLocation(FVector(0,0,-15.0f-Mesh->GetBoundingBox().Min.Z));
        CustomVisual->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        CustomVisual->RegisterComponent();
        UE_LOG(LogPX4Plane, Display, TEXT("Custom aircraft mesh: %s"), *CustomModel);
        }
    }

    if (!CameraScene.IsEmpty() && !LoadCameraScene(CameraScene))
    { Fail(TEXT("Cannot load the selected model's onboard cameras.")); return; }
    FString InitialCamera = TEXT("chase");
    FParse::Value(FCommandLine::Get(), TEXT("PX4Camera="), InitialCamera);
    if (!SelectCamera(FName(*InitialCamera)))
    { Fail(FString::Printf(TEXT("The selected model has no camera '%s'."), *InitialCamera)); return; }

    std::string Error;
    if (!Link.listen(Port, Error))
    {
        Fail(FString::Printf(TEXT("MAVLink listen failed: %s"), UTF8_TO_TCHAR(Error.c_str())));
        return;
    }
    Link.set_rover(bRover);
    ue_px4::GeoOrigin Origin;
    auto ReadOrigin = [](const TCHAR* Name,double& Value) {
        const FString Text=FPlatformMisc::GetEnvironmentVariable(Name);
        if (!Text.IsEmpty()) Value=FCString::Atod(*Text);
    };
    ReadOrigin(TEXT("PX4_HOME_LAT"),Origin.latitude);
    ReadOrigin(TEXT("PX4_HOME_LON"),Origin.longitude);
    ReadOrigin(TEXT("PX4_HOME_ALT"),Origin.altitude);
    if (!FMath::IsFinite(Origin.latitude) || FMath::Abs(Origin.latitude)>85 ||
        !FMath::IsFinite(Origin.longitude) || FMath::Abs(Origin.longitude)>180 || !FMath::IsFinite(Origin.altitude))
    { Fail(TEXT("Invalid PX4_HOME_LAT/LON/ALT origin.")); return; }
    Link.set_origin(Origin);
    SensorOrigin = Origin;
    UE_LOG(LogPX4Plane, Display, TEXT("PX4_SIM_LISTENING port=%d; waiting for PX4 SITL"), Port);
    if (!Link.accept_client(StartupTimeout, Error))
    {
        Fail(FString::Printf(TEXT("PX4 connection failed: %s"), UTF8_TO_TCHAR(Error.c_str())));
        return;
    }
    if (!Bootstrap())
    {
        return;
    }
    PreviousVelocity = FVector::ZeroVector;
    Body->SetSimulatePhysics(true);
    Body->WakeAllRigidBodies();
    PreviousSensorPhysics = ReadSensorPhysics();
    FString SensorModel;
    if (FParse::Value(FCommandLine::Get(), TEXT("XoviumSensorModel="), SensorModel))
    {
        SensorManager->SetProfileIdentity(FPaths::GetCleanFilename(FPaths::GetPath(SensorModel)), Port - 4560);
        if (!SensorManager->LoadModel(SensorModel))
            UE_LOG(LogPX4Plane, Warning, TEXT("XOVIUM_SENSORS: %s"), *SensorManager->LastError);
        for (const auto& Message : SensorManager->ImportDiagnostics)
            UE_LOG(LogPX4Plane, Display, TEXT("XOVIUM_SENSORS: %s"), *Message);
    }
    FString RoutingFile;
    const bool ExplicitRouting=FParse::Value(FCommandLine::Get(),TEXT("XoviumPx4SensorRoutes="),RoutingFile);
    if(!ExplicitRouting)RoutingFile=SensorRouter->GetRoutingProfilePath();
    if((ExplicitRouting||FPaths::FileExists(RoutingFile))&&!SensorRouter->QueueStartupProfile(RoutingFile))
        UE_LOG(LogPX4Plane,Warning,TEXT("XOVIUM_PX4_ROUTING: %s"),*SensorRouter->LastError);
    WallStart = FPlatformTime::Seconds();
    bReady = true;
    UE_LOG(LogPX4Plane, Display, TEXT("PX4_SIM_READY hz=%.3f speed=%.2f mass=%.2f kg flight_hz=250"),
        1.0 / StepSeconds, Speed, bRover ? ue_px4::rover_mass_kg : ue_px4::mass_kg);
}

bool APX4Plane::LoadCameraScene(const FString& ScenePath)
{
    FString Text;
    TSharedPtr<FJsonObject> Scene;
    if (!FFileHelper::LoadFileToString(Text, *ScenePath) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Scene) || !Scene)
        return false;
    const TArray<TSharedPtr<FJsonValue>>* Entries = nullptr;
    if (!Scene->TryGetArrayField(TEXT("cameras"), Entries) || Entries->Num() > 256) return false;

    // Scene export already composes link poses and converts FLU metres to Unreal
    // coordinates. The sibling sensor metadata supplies the authored aspect ratio.
    TSharedPtr<FJsonObject> Sensors;
    TMap<FString, TSharedPtr<FJsonObject>> Metadata;
    if (FFileHelper::LoadFileToString(Text, *FPaths::Combine(FPaths::GetPath(ScenePath), TEXT("sensors.json"))) &&
        FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Sensors) && Sensors)
    {
        const TArray<TSharedPtr<FJsonValue>>* Values = nullptr;
        if (Sensors->TryGetArrayField(TEXT("sensors"), Values))
            for (const auto& Value : *Values)
            {
                const auto Sensor = Value->AsObject();
                FString Name;
                if (Sensor && Sensor->TryGetStringField(TEXT("name"), Name)) Metadata.Add(Name, Sensor);
            }
    }
    struct Definition { FName Name; FVector Position; FQuat Rotation; float Fov, Aspect, Near; };
    TArray<Definition> Definitions;
    TSet<FName> Names;
    for (const auto& Entry : *Entries)
    {
        const auto Object = Entry->AsObject();
        FString Name;
        double Fov = 0;
        const TArray<TSharedPtr<FJsonValue>> *Position = nullptr, *Rotation = nullptr;
        if (!Object || !Object->TryGetStringField(TEXT("name"), Name) || Name.IsEmpty() ||
            !Object->TryGetNumberField(TEXT("fov"), Fov) || !FMath::IsFinite(Fov) || Fov <= 0 || Fov >= 180 ||
            !Object->TryGetArrayField(TEXT("position"), Position) || Position->Num() != 3 ||
            !Object->TryGetArrayField(TEXT("quaternion_wxyz"), Rotation) || Rotation->Num() != 4)
            return false;
        double P[3], Q[4];
        for (int32 I=0; I<3; ++I)
            if (!(*Position)[I]->TryGetNumber(P[I]) || !FMath::IsFinite(P[I])) return false;
        for (int32 I=0; I<4; ++I)
            if (!(*Rotation)[I]->TryGetNumber(Q[I]) || !FMath::IsFinite(Q[I])) return false;
        FQuat Quaternion(Q[1], Q[2], Q[3], Q[0]);
        if (Quaternion.SizeSquared() < SMALL_NUMBER) return false;
        Quaternion.Normalize();
        double Width=4, Height=3, Near=0.1;
        if (const auto* Sensor = Metadata.Find(Name))
        {
            FString Kind;
            if ((*Sensor)->TryGetStringField(TEXT("type"), Kind) && Kind != TEXT("camera")) continue;
            bool Enabled = true;
            (*Sensor)->TryGetBoolField(TEXT("enabled"), Enabled);
            if (!Enabled) continue;
            const TSharedPtr<FJsonObject>* Parameters = nullptr;
            if ((*Sensor)->TryGetObjectField(TEXT("parameters"), Parameters))
            {
                (*Parameters)->TryGetNumberField(TEXT("width"), Width);
                (*Parameters)->TryGetNumberField(TEXT("height"), Height);
                (*Parameters)->TryGetNumberField(TEXT("near"), Near);
            }
        }
        const FName Key(*Name);
        if (Key == TEXT("chase") || Names.Contains(Key) || !FMath::IsFinite(Width) ||
            !FMath::IsFinite(Height) || Width <= 0 || Height <= 0 || !FMath::IsFinite(Near) || Near <= 0)
            return false;
        Names.Add(Key);
        Definitions.Add({Key, FVector(P[0],P[1],P[2]), Quaternion,
                         static_cast<float>(Fov), static_cast<float>(Width/Height), static_cast<float>(Near*100)});
    }
    SelectCamera(TEXT("chase"));
    for (auto& Pair : OnboardCameras) Pair.Value->DestroyComponent();
    OnboardCameras.Empty(); CameraNearClip.Empty();
    for (const auto& Definition : Definitions)
    {
        auto* Component = NewObject<UCameraComponent>(this, MakeUniqueObjectName(this,
            UCameraComponent::StaticClass(), Definition.Name));
        AddInstanceComponent(Component);
        Component->SetupAttachment(Body);
        Component->SetRelativeLocationAndRotation(Definition.Position, Definition.Rotation);
        Component->FieldOfView = Definition.Fov;
        Component->AspectRatio = Definition.Aspect;
        Component->bConstrainAspectRatio = true;
        Component->bOverrideAspectRatioAxisConstraint = true;
        Component->AspectRatioAxisConstraint = AspectRatio_MaintainXFOV;
        Component->bAutoActivate = false;
        Component->RegisterComponent();
        Component->SetActive(false);
        OnboardCameras.Add(Definition.Name, Component);
        CameraNearClip.Add(Definition.Name, Definition.Near);
        UE_LOG(LogPX4Plane, Display, TEXT("Onboard camera %s: location=%s direction=%s HFOV=%.4f aspect=%.4f"),
               *Definition.Name.ToString(), *Definition.Position.ToString(),
               *Definition.Rotation.GetForwardVector().ToString(), Definition.Fov, Definition.Aspect);
    }
    return true;
}

bool APX4Plane::SelectCamera(FName Name)
{
    if (Name == TEXT("front")) Name = TEXT("camera_front");
    if (Name == TEXT("bottom") || Name == TEXT("down")) Name = TEXT("camera_down");
    if (Name != TEXT("chase") && !OnboardCameras.Contains(Name)) return false;
    Camera->SetActive(Name == TEXT("chase"));
    for (auto& Pair : OnboardCameras) Pair.Value->SetActive(Pair.Key == Name);
    SelectedCamera = Name;
    UE_LOG(LogPX4Plane, Display, TEXT("Camera view: %s (1 chase, 2 front, 3 bottom)"), *Name.ToString());
    return true;
}

void APX4Plane::CalcCamera(float DeltaTime, FMinimalViewInfo& OutResult)
{
    Super::CalcCamera(DeltaTime, OutResult);
    if (const float* Near = CameraNearClip.Find(SelectedCamera)) OutResult.PerspectiveNearClipPlane = *Near;
}

void APX4Plane::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
    Super::SetupPlayerInputComponent(PlayerInputComponent);
    PlayerInputComponent->BindKey(EKeys::One, IE_Pressed, this, &APX4Plane::ChaseView);
    PlayerInputComponent->BindKey(EKeys::Two, IE_Pressed, this, &APX4Plane::FrontView);
    PlayerInputComponent->BindKey(EKeys::Three, IE_Pressed, this, &APX4Plane::BottomView);
    PlayerInputComponent->BindKey(EKeys::F4, IE_Pressed, this, &APX4Plane::ToggleSensorPanel);
}
void APX4Plane::ChaseView() { SelectCamera(TEXT("chase")); }
void APX4Plane::FrontView() { SelectCamera(TEXT("camera_front")); }
void APX4Plane::BottomView() { SelectCamera(TEXT("camera_down")); }

void APX4Plane::ConfigureRover()
{
    Body->SetBoxExtent(FVector(20, 18, 8));
    Body->BodyInstance.InertiaTensorScale = FVector(1, 1, 1);
    CameraArm->TargetArmLength = 350;
    for (const auto& Visual : Visuals) Visual->SetVisibility(false);
    UStaticMesh* Cube = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
    UStaticMesh* Cylinder = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    auto Visual = [&](FName Name, UStaticMesh* Mesh, FVector Position, FVector Scale, FRotator Rotation)
    {
        auto* Part = NewObject<UStaticMeshComponent>(this, Name);
        AddInstanceComponent(Part); Part->SetupAttachment(Body);
        Part->SetMobility(EComponentMobility::Movable); Part->SetStaticMesh(Mesh);
        Part->SetRelativeLocation(Position); Part->SetRelativeScale3D(Scale);
        Part->SetRelativeRotation(Rotation); Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Part->RegisterComponent(); Visuals.Add(Part);
    };
    Visual(TEXT("RoverChassis"), Cube, FVector::ZeroVector, FVector(.4,.32,.16), FRotator::ZeroRotator);
    for (int32 X : {-1, 1}) for (int32 Y : {-1, 1})
        Visual(FName(*FString::Printf(TEXT("RoverWheel_%d_%d"),X,Y)), Cylinder,
            FVector(X*15,Y*15,-5), FVector(.20,.20,.07), FRotator(0,0,90));
}

void APX4Plane::ApplyRoverForces()
{
    const FQuat Rotation=Body->GetComponentQuat();
    const FVector Up=Rotation.GetUpVector();
    const FVector Forward=Rotation.GetForwardVector();
    FCollisionQueryParams Query(SCENE_QUERY_STAT(RoverWheelContact), true, this);
    for (int32 X : {-1, 1}) for (int32 Y : {-1, 1})
    {
        const FVector Mount=Body->GetComponentTransform().TransformPosition(FVector(X*15,Y*15,0));
        FHitResult Hit;
        if (!GetWorld()->LineTraceSingleByChannel(Hit,Mount,Mount-Up*30,ECC_Visibility,Query)) continue;
        const FVector Normal=Hit.ImpactNormal.GetSafeNormal();
        if (FVector::DotProduct(Normal,Up)<.3) continue;
        const FVector Velocity=Body->GetPhysicsLinearVelocityAtPoint(Hit.ImpactPoint)*.01;
        const double Load=ue_px4::rover_normal_force(Hit.Distance*.01,FVector::DotProduct(Velocity,Normal));
        if (Load<=0) continue;
        const FVector Tangent=FVector::VectorPlaneProject(Forward,Normal).GetSafeNormal();
        const FVector Side=FVector::CrossProduct(Normal,Tangent).GetSafeNormal();
        const double Command=Y>0 ? Controls.right_wheel : Controls.left_wheel;
        const auto Tire=ue_px4::rover_tire_force(Load,FVector::DotProduct(Velocity,Tangent),
            FVector::DotProduct(Velocity,Side),Command,Controls.armed);
        const FVector Force=(Normal*Load+Tangent*Tire.longitudinal+Side*Tire.lateral)*100;
        Body->AddForceAtLocation(Force,Hit.ImpactPoint);
    }
}

bool APX4Plane::Bootstrap()
{
    const double Deadline = FPlatformTime::Seconds() + StartupTimeout;
    const ue_px4::State FrozenState = ReadState(FVector::ZeroVector);
    std::string Error;
    if (bRover)
    {
        if (!Link.send_state(FrozenState,TimeUs,Error))
        { Fail(FString::Printf(TEXT("Initial rover sensors failed: %s"),UTF8_TO_TCHAR(Error.c_str()))); return false; }
        return true;
    }
    while (FPlatformTime::Seconds() < Deadline)
    {
        if (!Link.send_state(FrozenState, TimeUs, Error))
        {
            Fail(FString::Printf(TEXT("Initial sensor send failed: %s"), UTF8_TO_TCHAR(Error.c_str())));
            return false;
        }
        const auto Result = Link.receive_controls(Controls, FlightStepSeconds, Error);
        if (Result == ue_px4::MavlinkLink::ReceiveResult::Controls)
        {
            bHaveControls = true;
            LastFlightControlsUs = TimeUs;
            return true;
        }
        if (Result != ue_px4::MavlinkLink::ReceiveResult::Timeout)
        {
            Fail(FString::Printf(TEXT("PX4 bootstrap failed: %s"), UTF8_TO_TCHAR(Error.c_str())));
            return false;
        }
        TimeUs += FlightStepUs;
    }
    Fail(TEXT("Timed out waiting for PX4 HIL_ACTUATOR_CONTROLS during startup."));
    return false;
}

ue_px4::State APX4Plane::ReadState(const FVector& AccelerationWorldCm) const
{
    ue_px4::State State;
    State.position_ned_m = PolarToNed(Body->GetComponentLocation());
    State.velocity_ned_mps = PolarToNed(Body->GetPhysicsLinearVelocity());
    State.acceleration_ned_mps2 = PolarToNed(AccelerationWorldCm);
    const FQuat Rotation = Body->GetComponentQuat();
    const FVector RatesBody = Rotation.UnrotateVector(Body->GetPhysicsAngularVelocityInRadians());
    State.angular_velocity_frd_radps = AxialToFrd(RatesBody);
    State.attitude_frd_to_ned = {Rotation.W, -Rotation.X, -Rotation.Y, Rotation.Z};
    return State;
}

void APX4Plane::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);
    if (!bReady || bFailed)
    {
        return;
    }
    if (!FMath::IsNearlyEqual(static_cast<double>(DeltaSeconds), StepSeconds, 0.000001))
    {
        Fail(FString::Printf(TEXT("World dt %.9f differs from sensor dt %.9f; run standalone -game without time dilation."),
            DeltaSeconds, StepSeconds));
        return;
    }
    const bool ControlBoundary = CompletedSteps % StepsPerFlightFrame == 0;
    if (bRover && ControlBoundary)
    {
        std::string Error;
        const auto Result=Link.receive_controls(Controls,0,Error);
        if (Result==ue_px4::MavlinkLink::ReceiveResult::Controls) LastRoverControlsUs=TimeUs;
        else if (Result!=ue_px4::MavlinkLink::ReceiveResult::Timeout)
        { Fail(FString::Printf(TEXT("PX4 rover controls disconnected: %s"),UTF8_TO_TCHAR(Error.c_str()))); return; }
        // Disarm stops rover publication; expire the cached drive within 200ms.
        if (!LastRoverControlsUs || TimeUs-LastRoverControlsUs>200000) Controls={};
    }
    else if (!bRover && ControlBoundary && !bHaveControls)
    {
        std::string Error;
        const auto Result=Link.receive_controls(Controls,bWaitForFlightControls?ControlTimeout:0,Error);
        if(Result==ue_px4::MavlinkLink::ReceiveResult::Controls)LastFlightControlsUs=TimeUs;
        else if(Result==ue_px4::MavlinkLink::ReceiveResult::Timeout&&!bWaitForFlightControls)
        {
            // With no fresh primary IMU, PX4 may publish no actuator update.
            // Keep advancing the simulation clock to the next real sample;
            // prolonged loss expires held drive instead of retaining it forever.
            if(!LastFlightControlsUs||TimeUs-LastFlightControlsUs>200000)Controls={};
        }
        else
        {
            Fail(FString::Printf(TEXT("PX4 controls stopped: %s"), UTF8_TO_TCHAR(Error.c_str())));
            return;
        }
    }
    if (ControlBoundary) bHaveControls = false;

    if (Speed > 0)
    {
        const double TargetWall = WallStart + static_cast<double>(CompletedSteps) * StepSeconds / Speed;
        const double Remaining = TargetWall - FPlatformTime::Seconds();
        if (Remaining > 0)
        {
            FPlatformProcess::SleepNoStats(static_cast<float>(Remaining));
        }
    }

    const FQuat Rotation = Body->GetComponentQuat();
    const FVector VelocityBody = Rotation.UnrotateVector(Body->GetPhysicsLinearVelocity());
    const FVector RatesBody = Rotation.UnrotateVector(Body->GetPhysicsAngularVelocityInRadians());
    if (bRover)
    {
        ApplyRoverForces();
        bStepPending = true;
        return;
    }
    AppliedControls = ue_px4::filter_controls(AppliedControls, Controls, StepSeconds);
    const auto Wrench = ue_px4::aerodynamic_wrench(PolarToNed(VelocityBody),
        AxialToFrd(RatesBody), AppliedControls);
    const double Launch = Catapult.forward(Controls.armed, StepSeconds, ue_px4::mass_kg);
    const FVector ForceBody((Wrench.force_frd_n.x + Launch) * 100.0,
        Wrench.force_frd_n.y * 100.0, (2.0 * Launch - Wrench.force_frd_n.z) * 100.0);
    const FVector TorqueBody(-Wrench.torque_frd_nm.x * 10000.0,
        -Wrench.torque_frd_nm.y * 10000.0, Wrench.torque_frd_nm.z * 10000.0);
    Body->AddForce(Rotation.RotateVector(ForceBody));
    Body->AddTorqueInRadians(Rotation.RotateVector(TorqueBody));
    bStepPending = true;
}

void APX4Plane::PostPhysicsTick(float                 )
{
    if (!bReady || bFailed || !bStepPending)
    {
        return;
    }
    bStepPending = false;
    const FVector Velocity = Body->GetPhysicsLinearVelocity();
    if (Velocity.ContainsNaN() ||
        Body->GetComponentLocation().ContainsNaN() || Body->GetComponentQuat().ContainsNaN())
    {
        Fail(TEXT("Chaos returned a non-finite aircraft state."));
        return;
    }
    TimeUs += StepUs;
    ++CompletedSteps;
    AnimateModel();
    FSensorPhysicsState SensorState = ReadSensorPhysics();
    SensorState.AccelerationNedMps2 = (SensorState.VelocityNedMps - PreviousSensorPhysics.VelocityNedMps) / StepSeconds;
    SensorState.AngularAccelerationNedRadps2 = (SensorState.AngularVelocityNedRadps - PreviousSensorPhysics.AngularVelocityNedRadps) / StepSeconds;
    PreviousSensorPhysics = SensorState;
    SensorManager->SubmitPhysicsState(SensorState);
    // Modular sensors see each completed Chaos step; flight sensors preserve
    // the existing 4 ms PX4 actuator exchange and its interval acceleration.
    if (CompletedSteps % StepsPerFlightFrame == 0)
    {
        const FVector Acceleration = (Velocity - PreviousVelocity) / FlightStepSeconds;
        PreviousVelocity = Velocity;
        std::string Error;ue_px4::ManagedSensorFrame Routed;
        const bool HaveRouting=SensorRouter->BuildFrame(TimeUs,Routed);
        if (!Link.send_state(ReadState(Acceleration), TimeUs, Error,HaveRouting?&Routed:nullptr))
        {
            Fail(FString::Printf(TEXT("Sensor send failed: %s"), UTF8_TO_TCHAR(Error.c_str())));
            return;
        }
        if(HaveRouting)SensorRouter->MarkFrameSent(TimeUs);
        bWaitForFlightControls=!HaveRouting||Routed.imu!=ue_px4::SensorInput::NoUpdate;
    }
    if (CompletedSteps % static_cast<uint64>(FMath::Max(1.0, 5.0 / StepSeconds)) == 0)
    {
        const double WallElapsed = FPlatformTime::Seconds() - WallStart;
        if(SensorRouter->Configuration.bEnabled)
        {
            for(const auto& Route:SensorRouter->GetRoutingStatus())UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_PX4_ROUTE channel=%s id=%s state=%s sent=%lld source_time_us=%lld age=%.6f diagnostic=%s"),*Route.Channel,*Route.SensorId,*StaticEnum<EPX4SensorRouteState>()->GetNameStringByValue(int64(Route.State)),static_cast<long long>(Route.SentSamples),static_cast<long long>(Route.SampleTimeUs),Route.AgeSeconds,*Route.Diagnostic);
        }
        if(!SensorRouter->LastError.IsEmpty())UE_LOG(LogPX4Plane,Warning,TEXT("XOVIUM_PX4_ROUTING: %s"),*SensorRouter->LastError);
        UE_LOG(LogPX4Plane, Display, TEXT("PX4_SIM time=%.2f s real_time_factor=%.2f airspeed=%.2f m/s armed=%d"),
            static_cast<double>(CompletedSteps) * StepSeconds,
            static_cast<double>(CompletedSteps) * StepSeconds / FMath::Max(0.001, WallElapsed),
            Velocity.Size() * 0.01, Controls.armed ? 1 : 0);
        for (auto* Sensor : SensorManager->GetAllSensors())
        {
            const auto& Status = Sensor->GetNativeSensorStatus();
            const bool FlightSelected=SensorRouter->Configuration.bEnabled&&SensorRouter->GetRoutingStatus().ContainsByPredicate([&](const FPX4SensorRouteStatus& R){return R.SensorId==Sensor->Configuration.SensorId;});
            UE_LOG(LogPX4Plane, Display, TEXT("XOVIUM_SENSOR type=%s id=%s samples=%lld time_us=%lld enabled=%d simulation_only=%d diagnostic=%s"),
                *XoviumSensors::KindName(Sensor->Configuration.Kind), *Sensor->Configuration.SensorId,
                static_cast<long long>(Status.SampleCount), static_cast<long long>(Status.LastTimeUs), Sensor->Configuration.bEnabled, !FlightSelected, *Status.Diagnostic);
            if(Sensor->Configuration.Kind==ESimSensorKind::OpticalFlow)
            {
                const auto& M=Status.LastOpticalFlow;
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_OPTICAL_FLOW id=%s samples=%lld capture_us=%lld delivery_us=%lld start_us=%lld quality=%d gyro=%d valid=%d skipped=%lld"),*Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(M.TimeUs),static_cast<long long>(M.DeliveryTimeUs),static_cast<long long>(M.IntegrationStartTimeUs),M.Quality,M.bGyroAvailable,M.Validate(),static_cast<long long>(M.SkippedCaptures));
            }
            if(Sensor->Configuration.Kind==ESimSensorKind::Lidar||Sensor->Configuration.Kind==ESimSensorKind::GpuLidar||Sensor->Configuration.Kind==ESimSensorKind::RayLidar)
            {
                const auto& M=Status.LastLidar;int32 Hits=0;double Nearest=Sensor->Configuration.MaxRangeM;
                for(int32 I=0;I<M.RangesM.Num();++I)if(M.Hits.IsValidIndex(I)&&M.Hits[I]){++Hits;Nearest=FMath::Min(Nearest,M.RangesM[I]);}
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_LIDAR id=%s samples=%lld time_us=%lld rays=%d hits=%d bytes=%d valid=%d nearest_m=%.9f"),*Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(M.TimeUs),M.RangesM.Num(),Hits,M.PointCloudData.Num(),M.Validate(),Hits?Nearest:0.);
                if(M.bGpuRendered)UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_GPU_LIDAR id=%s capture_us=%lld delivery_us=%lld faces=%d skipped=%lld"),*Sensor->Configuration.SensorId,static_cast<long long>(M.TimeUs),static_cast<long long>(M.DeliveryTimeUs),M.RenderFaceSize,static_cast<long long>(M.SkippedCaptures));
            }
            if(Sensor->Configuration.Kind==ESimSensorKind::Dvl)
            {
                const auto& M=Status.LastDvl;
                for(const auto& Estimate:M.Estimates)
                {
                    const auto& Data=Estimate.WaterDataset;
                    const auto& V=Estimate.VelocityReferenceFrdMps;
                    UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_DVL id=%s samples=%lld time_us=%lld mode=%d valid=%d available=%d velocity=%d locked=%d source=%d bound=%d revision=%s lookup_us=%lld fallbacks=%d retained=%d vx=%.12f vy=%.12f vz=%.12f"),
                        *Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(M.TimeUs),int32(Estimate.Mode),M.Validate(),Estimate.bDataAvailable,Estimate.bHasVelocity,Estimate.LockedBeams,int32(Estimate.WaterSource),Data.bBound,*Data.DatasetRevision.ToString(EGuidFormats::Digits),static_cast<long long>(Data.LastLookupUs),Estimate.WaterFallbackAxisSamples,Data.bUsingPreviousDataset,V.X,V.Y,V.Z);
                }
                // Current physical mount velocity is independent of the sensor's estimator.
                // Consumers must compare timestamps before using this alongside a reading.
                const auto Position=XoviumSensors::MountPosition(SensorState,Sensor->Configuration);
                const auto PointVelocity=XoviumSensors::UnrealToNed(Body->GetPhysicsLinearVelocityAtPoint(XoviumSensors::NedToUnreal(Position)));
                const auto Q=XoviumSensors::MountAttitude(SensorState,Sensor->Configuration)*XoviumSensors::FluRotationToFrd(XoviumSensors::RpyRotation(Sensor->Configuration.Dvl.ReferenceRpyFluRad));
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_DVL_MOUNT id=%s time_us=%lld vx=%.12f vy=%.12f vz=%.12f qx=%.12f qy=%.12f qz=%.12f qw=%.12f"),
                    *Sensor->Configuration.SensorId,static_cast<long long>(SensorState.TimeUs),PointVelocity.X,PointVelocity.Y,PointVelocity.Z,Q.X,Q.Y,Q.Z,Q.W);
            }
            if(Sensor->Configuration.Kind==ESimSensorKind::Touch)
            {
                const auto& M=Status.LastTouch;
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_TOUCH id=%s samples=%lld time_us=%lld valid=%d available=%d contact=%d armed=%d events=%lld last_event_us=%lld elapsed_s=%.17g"),*Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(M.TimeUs),M.Validate(),M.bDataAvailable,M.bInContact,M.bArmed,static_cast<long long>(M.EventCount),static_cast<long long>(M.LastEventTimeUs),M.ContactDurationSeconds);
            }
            if(Sensor->Configuration.Kind==ESimSensorKind::Environmental)
            {
                const auto& M=Status.LastEnvironmental;
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_ENVIRONMENT id=%s samples=%lld time_us=%lld output=%d valid=%d units=%s scalar=%.12f vx=%.12f vy=%.12f vz=%.12f x=%.9f y=%.9f z=%.9f"),*Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(M.TimeUs),int32(M.Output),M.Validate(),M.Units.IsEmpty()?TEXT("-"):*M.Units,M.ScalarValue,M.VectorValue.X,M.VectorValue.Y,M.VectorValue.Z,M.FieldCoordinates.X,M.FieldCoordinates.Y,M.FieldCoordinates.Z);
            }
            if(Sensor->Configuration.Kind==ESimSensorKind::LogicalAudio)
            {
                const auto& M=Status.LastLogicalAudio;const auto* D=M.Detections.IsEmpty()?nullptr:&M.Detections[0];
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_AUDIO id=%s samples=%lld time_us=%lld sources=%d valid=%d playing=%d source_id=%s own_vehicle=%d level=%.12f distance_m=%.9f"),*Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(M.TimeUs),M.Detections.Num(),M.Validate(),M.bSourcePlaying,D?*D->SourceId:TEXT("-"),D&&D->SourceVehicleId==M.VehicleId,D?D->Level:0.,D?D->DistanceM:0.);
            }
            if(Sensor->Configuration.Kind==ESimSensorKind::LogicalCamera)
            {
                const auto& M=Status.LastLogicalCamera;const auto OwnId=GetWorld()->GetSubsystem<USensorWorldSubsystem>()->LogicalModelId(this);
                const auto* Own=M.Detections.FindByPredicate([&](const auto& D){return D.ModelId==OwnId;});const auto P=Own?Own->PositionFrdM:FVector::ZeroVector;
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_LOGICAL id=%s samples=%lld time_us=%lld models=%d valid=%d owner=%d owner_x=%.9f owner_y=%.9f owner_z=%.9f"),*Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(M.TimeUs),M.Detections.Num(),M.Validate(),Own!=nullptr,P.X,P.Y,P.Z);
            }
            if(Sensor->Configuration.Kind==ESimSensorKind::WideAngleCamera)
            {
                const auto& M=Status.LastImage;
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_WIDE id=%s samples=%lld capture_us=%lld delivery_us=%lld width=%d height=%d bytes=%d calibrated=%d hfov=%.9f faces=%d skipped=%lld"),
                    *Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(M.TimeUs),static_cast<long long>(M.DeliveryTimeUs),M.Width,M.Height,M.Pixels.Num(),M.Calibration.bWideAngle&&M.Calibration.Validate(),M.Calibration.Lens.HorizontalFovRad,M.Calibration.Lens.Lens.EnvironmentSize,static_cast<long long>(M.SkippedCaptures));
            }
            if(Sensor->Configuration.Kind==ESimSensorKind::ThermalCamera)
            {
                const auto& M=Status.LastThermal;double Centre=0;M.ReadTemperature(M.Width/2,M.Height/2,Centre);
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_THERMAL id=%s samples=%lld capture_us=%lld delivery_us=%lld width=%d height=%d bytes=%d centre_k=%.6f resolution_k=%.9f skipped=%lld"),
                    *Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(M.TimeUs),static_cast<long long>(M.DeliveryTimeUs),M.Width,M.Height,M.Pixels.Num(),Centre,M.LinearResolutionK,static_cast<long long>(M.SkippedCaptures));
            }
            if(Sensor->Configuration.Kind==ESimSensorKind::BoundingBoxCamera)
            {
                const auto& M=Status.LastBoundingBox;
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_BOUNDING_BOX id=%s samples=%lld capture_us=%lld delivery_us=%lld width=%d height=%d rgb_bytes=%d boxes=%d skipped=%lld"),
                    *Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(M.TimeUs),static_cast<long long>(M.DeliveryTimeUs),M.Width,M.Height,M.Rgb8.Num(),M.Boxes.Num(),static_cast<long long>(M.SkippedCaptures));
            }
            if(Sensor->Configuration.Kind==ESimSensorKind::SegmentationCamera)
            {
                const auto& M=Status.LastSegmentation;
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_SEGMENTATION id=%s samples=%lld capture_us=%lld delivery_us=%lld width=%d height=%d label_bytes=%d color_bytes=%d objects=%d skipped=%lld"),
                    *Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(M.TimeUs),static_cast<long long>(M.DeliveryTimeUs),M.Width,M.Height,M.LabelsRgb8.Num(),M.ColoredRgb8.Num(),M.VisibleObjects.Num(),static_cast<long long>(M.SkippedCaptures));
            }
            if(Sensor->Configuration.Kind==ESimSensorKind::RgbdCamera)
            {
                const auto& R=Status.LastRgbd;
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_RGBD id=%s samples=%lld capture_us=%lld delivery_us=%lld width=%d height=%d color_bytes=%d depth_bytes=%d cloud_bytes=%d color_us=%lld depth_us=%lld cloud_us=%lld skipped=%lld"),
                    *Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(R.TimeUs),static_cast<long long>(R.DeliveryTimeUs),R.Depth.Width,R.Depth.Height,R.Color.Pixels.Num(),R.Depth.Pixels.Num(),R.PointCloud.Data.Num(),static_cast<long long>(R.Color.TimeUs),static_cast<long long>(R.Depth.TimeUs),static_cast<long long>(R.PointCloud.TimeUs),static_cast<long long>(R.SkippedCaptures));
            }
            if (Sensor->Configuration.Kind == ESimSensorKind::OpticalTactile)
            {
                const auto& T=Status.LastOpticalTactile;
                UE_LOG(LogPX4Plane,Display,TEXT("XOVIUM_TACTILE id=%s samples=%lld capture_us=%lld delivery_us=%lld width=%d height=%d valid_pixels=%d skipped=%lld"),
                    *Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),static_cast<long long>(T.TimeUs),static_cast<long long>(T.DeliveryTimeUs),T.Width,T.Height,T.ValidPixelCount,static_cast<long long>(T.SkippedCaptures));
            }
            if (Sensor->Configuration.Kind == ESimSensorKind::Contact)
            {
                const auto& Contact=Status.LastContact;int32 ForcePoints=0;for(const auto& Point:Contact.Points)if(Point.bForceAvailable)++ForcePoints;
                UE_LOG(LogPX4Plane, Display, TEXT("XOVIUM_CONTACT id=%s samples=%lld available=%d points=%d force_points=%d truncated=%d"),
                    *Sensor->Configuration.SensorId,static_cast<long long>(Status.SampleCount),Contact.bDataAvailable,Contact.Points.Num(),ForcePoints,Contact.bTruncated);
            }
            if (Sensor->Configuration.Kind == ESimSensorKind::Imu)
                UE_LOG(LogPX4Plane, Display, TEXT("XOVIUM_IMU id=%s samples=%lld time_us=%lld enabled=%d simulation_only=%d"),
                    *Sensor->Configuration.SensorId, static_cast<long long>(Status.SampleCount), static_cast<long long>(Status.LastTimeUs), Sensor->Configuration.bEnabled, !FlightSelected);
        }
    }
}

void APX4Plane::Fail(const FString& Reason)
{
    bFailed = true;
    bReady = false;
    Body->SetSimulatePhysics(false);
    Link.close();
    UE_LOG(LogPX4Plane, Error, TEXT("PX4_SIM_FAILED: %s"), *Reason);
    FPlatformMisc::RequestExitWithStatus(false, 1);
}

void APX4Plane::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    bReady = false;
    if (SensorPanel) SensorPanel->RemoveFromParent();
    Link.close();
    Super::EndPlay(EndPlayReason);
}

FSensorPhysicsState APX4Plane::ReadSensorPhysics() const
{
    FSensorPhysicsState State;
    auto Polar = [](const FVector& V) { return FVector(V.X, V.Y, -V.Z) * .01; };
    State.TimeUs = static_cast<int64>(TimeUs);
    State.PhysicsStepSeconds = StepSeconds;
    State.OriginLatitudeDeg = SensorOrigin.latitude;
    State.OriginLongitudeDeg = SensorOrigin.longitude;
    State.OriginAltitudeM = SensorOrigin.altitude;
    State.PositionNedM = Polar(Body->GetComponentLocation());
    State.CenterOfMassNedM = Polar(Body->GetCenterOfMass());
    State.VelocityNedMps = Polar(Body->GetPhysicsLinearVelocityAtPoint(Body->GetCenterOfMass()));
    const FQuat Q = Body->GetComponentQuat();
    State.BodyFrdToNed = XoviumSensors::UnrealRotationToNed(Q);
    const FVector W = Body->GetPhysicsAngularVelocityInRadians();
    State.AngularVelocityNedRadps = XoviumSensors::UnrealAxialToNed(W);
    State.GravityNedMps2 = FVector(0, 0, -GetWorld()->GetGravityZ() * .01);
    return State;
}

void APX4Plane::ToggleSensorPanel()
{
    auto* Player = Cast<APlayerController>(GetController());
    if (!Player || !FApp::CanEverRender()) return;
    if (SensorPanel && SensorPanel->IsInViewport())
    {
        SensorPanel->RemoveFromParent(); Player->SetInputMode(FInputModeGameOnly()); Player->bShowMouseCursor = false;
        return;
    }
    if (!SensorPanel)
    {
        SensorPanel = CreateWidget<USensorManagerWidget>(Player);
        SensorPanel->SetManager(SensorManager);
        SensorPanel->OnFlightRoutingAction.AddDynamic(this,&APX4Plane::HandleFlightRouting);
        SensorPanel->OnCloseRequested.AddDynamic(this, &APX4Plane::ToggleSensorPanel);
    }
    SensorPanel->AddToViewport(10);
    int32 Width = 0, Height = 0; Player->GetViewportSize(Width, Height);
    const float Scale = FMath::Max(.1f, UWidgetLayoutLibrary::GetViewportScale(Player));
    SensorPanel->SetDesiredSizeInViewport(FVector2D(FMath::Min(510, Width - 24), FMath::Min(860, Height - 24)) / Scale);
    SensorPanel->SetPositionInViewport(FVector2D(12, 12));
    FInputModeGameAndUI Mode; Mode.SetWidgetToFocus(SensorPanel->TakeWidget()); Mode.SetHideCursorDuringCapture(false);
    Player->SetInputMode(Mode); Player->bShowMouseCursor = true;
}

void APX4Plane::HandleFlightRouting(FName Action,const FString& Json)
{
    bool Update=false;
    if(Action==TEXT("Apply"))Update=SensorRouter->ConfigureRoutingJson(Json);
    else if(Action==TEXT("Save"))SensorRouter->SaveRoutingProfile();
    else if(Action==TEXT("Load"))Update=SensorRouter->LoadRoutingProfile();
    if(SensorPanel)SensorPanel->SetFlightRoutingText(SensorRouter->GetRoutingJson(),SensorRouter->DescribeRouting(),Update);
}
