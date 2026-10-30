#include "SensorSdfImport.h"
namespace XoviumSensors::Sdf
{
void FImport::Camera(FElement* S)
{
    auto* E=Reader.Child(S,"camera");Config.ImageWidth=320;Config.ImageHeight=240;Config.HorizontalFovRad=1.047;
    Config.MinRangeM=.1;Config.MaxRangeM=100;Config.Camera.bHideOwner=false;
    Config.Camera.bPublishPointCloud=Config.Kind==ESimSensorKind::RgbdCamera;
    Config.WideAngle.EnvironmentSize=256;Config.WideAngle.Function=EWideAngleFunction::Tan;
    FString Name;if(Reader.Attribute(E,"name",Name))Config.Sdf.Properties.Add(TEXT("camera.name"),Name);
    Bool(E,"triggered",Config.Camera.bTriggered);Num(E,"horizontal_fov",Config.HorizontalFovRad);
    SaveText(E,"camera_info_topic",TEXT("camera.camera_info_topic"),TEXT("Camera-info topic retained as metadata; native image publications include calibration."));
    SaveText(E,"trigger_topic",TEXT("camera.trigger_topic"),TEXT("Trigger topic retained as metadata; use the native RequestCapture API or Blueprint node."));
    Str(E,"optical_frame_id",Config.Camera.OpticalFrameId);
    auto* Image=Reader.Child(E,"image");Int(Image,"width",Config.ImageWidth);Int(Image,"height",Config.ImageHeight);
    FString Format=TEXT("R8G8B8");Str(Image,"format",Format);
    const TMap<FString,ECameraPixelFormat> Formats={
        {TEXT("R8G8B8"),ECameraPixelFormat::Rgb8},{TEXT("RGB_INT8"),ECameraPixelFormat::Rgb8},
        {TEXT("L8"),ECameraPixelFormat::Mono8},{TEXT("L_INT8"),ECameraPixelFormat::Mono8},{TEXT("L16"),ECameraPixelFormat::Mono16},{TEXT("L_INT16"),ECameraPixelFormat::Mono16},
        {TEXT("BAYER_RGGB8"),ECameraPixelFormat::BayerRggb8},{TEXT("BAYER_BGGR8"),ECameraPixelFormat::BayerBggr8},
        {TEXT("BAYER_GBRG8"),ECameraPixelFormat::BayerGbrg8},{TEXT("BAYER_GRBG8"),ECameraPixelFormat::BayerGrbg8},{TEXT("R_FLOAT32"),ECameraPixelFormat::Depth32f}};
    if(const auto* F=Formats.Find(Format))Config.Camera.ColorFormat=*F;else Reader.Error(Image,TEXT("Unsupported native camera pixel format: ")+Format);
    if(Config.Kind==ESimSensorKind::OpticalFlow&&(Config.ImageWidth!=64||Config.ImageHeight!=64||Config.Camera.ColorFormat!=ECameraPixelFormat::Mono8))
        Reader.Error(Image,TEXT("Pinned Classic optical-flow plugin requires 64x64 L8 images. Other bounded Mono8 sizes are a native configuration extension, not a source-compatible import."));
    if(Config.Kind==ESimSensorKind::DepthCamera)
    {
        Config.Sdf.Properties.Add(TEXT("camera.image.format"),Format);
        Warn(Image,TEXT("Depth cameras publish metric R_FLOAT32, independent of the ordinary image format."));
        // ColorFormat describes only a color plane. The depth component fixes
        // its own output to R32F and still validates this shared configuration.
        Config.Camera.ColorFormat=ECameraPixelFormat::Rgb8;
    }
    if(Config.Kind==ESimSensorKind::ThermalCamera&&Config.Camera.ColorFormat!=ECameraPixelFormat::Mono8&&Config.Camera.ColorFormat!=ECameraPixelFormat::Mono16)
    {Warn(Image,TEXT("Gazebo thermal cameras default to L16 when the requested format is not L8 or L16."));Config.Camera.ColorFormat=ECameraPixelFormat::Mono16;}
    if(auto* AA=Reader.Child(Image,"anti_aliasing"))
    {double Value=0;if(Reader.Number(AA,Value)){if(Value<0||Value>64||FMath::FloorToDouble(Value)!=Value)Reader.Error(AA,TEXT("Invalid anti_aliasing sample count."));Config.Sdf.Properties.Add(TEXT("camera.image.anti_aliasing"),FString::Printf(TEXT("%.17g"),Value));Warn(AA,TEXT("Anti-aliasing sample count retained as metadata; native capture uses the Unreal rendering path."));}}
    auto* Clip=Reader.Child(E,"clip");Num(Clip,"near",Config.MinRangeM);Num(Clip,"far",Config.MaxRangeM);
    if(auto* N=Reader.Child(E,"noise"))
    {
        FString Type=TEXT("gaussian");Str(N,"type",Type);double Mean=0,StdDev=0;Num(N,"mean",Mean);Num(N,"stddev",StdDev);
        if(StdDev<0)Reader.Error(N,TEXT("Image noise standard deviation must be nonnegative."));
        if(Type==TEXT("gaussian")){Config.Camera.NoiseMean=Mean;Config.Camera.NoiseStdDev=StdDev;}
        else if(Type!=TEXT("none"))Reader.Error(N,TEXT("Camera noise supports none or gaussian."));
        if(Config.Kind==ESimSensorKind::ThermalCamera&&(Mean!=0||StdDev!=0))
        {Reader.Error(N,TEXT("Pinned Ogre thermal output ignores camera noise; use explicit native Kelvin noise instead."));}
    }
    if(auto* D=Reader.Child(E,"depth_camera"))
    {
        FString Output=TEXT("depths");Str(D,"output",Output);if(Output!=TEXT("depths"))Reader.Error(D,TEXT("Unsupported depth output mode."));
        if(auto* DC=Reader.Child(D,"clip"))
        {
            if(Config.Kind!=ESimSensorKind::RgbdCamera)Reader.Error(DC,TEXT("Separate depth clips are supported by the RGBD sensor only."));
            if(auto* N=Reader.Child(DC,"near")){Config.Camera.bOverrideDepthNear=true;Reader.Number(N,Config.Camera.DepthNearM);}
            if(auto* F=Reader.Child(DC,"far")){Config.Camera.bOverrideDepthFar=true;Reader.Number(F,Config.Camera.DepthFarM);}
        }
    }
    if(auto* P=Reader.Child(E,"pose"))
    {
        FVector Position=FVector::ZeroVector;FQuat Rotation=FQuat::Identity;FString Relative;Pose(P,Position,Rotation,Relative);
        Config.Sdf.Properties.Add(TEXT("camera.pose"),FString(UTF8_TO_TCHAR(P->GetText()?P->GetText():"")));
        if(!Relative.IsEmpty())Config.Sdf.Properties.Add(TEXT("camera.pose.relative_to"),Relative);
        Warn(P,TEXT("Pinned camera sensors use the outer sensor pose, not camera/pose. Camera pose is retained as metadata."));
    }
    if(auto* Mask=Reader.Child(E,"visibility_mask"))
    {
        double Value=4294967295.;
        if(Reader.Number(Mask,Value))
        {
            if(Value<0||Value>4294967295.||FMath::FloorToDouble(Value)!=Value)
                Reader.Error(Mask,TEXT("Camera visibility_mask must be a 32-bit unsigned integer (0–4294967295)."));
            else
            {
                Config.Camera.VisibilityMask=int64(Value);
                if(Value!=4294967295.)
                {
                    if(Config.Kind!=ESimSensorKind::Camera&&Config.Kind!=ESimSensorKind::WideAngleCamera&&Config.Kind!=ESimSensorKind::OpticalFlow)
                        Warn(Mask,TEXT("Native cameras honor visibility masks in every output plane. Pinned Ogre2 depth, RGBD, thermal, segmentation and bounding-box passes ignore the camera mask; native filtering is an explicit extension."));
                    if(uint32(Value)&0xc0100000u)
                        Warn(Mask,TEXT("Native visual masks support all 32 bits. Ogre2 reserves the top two bits and strips particle bit 0x00100000 from ordinary visuals."));
                }
            }
        }
    }
    if(auto* Save=Reader.Child(E,"save"))
    {
        FString Enabled;Reader.Attribute(Save,"enabled",Enabled,true);
        if(!Enabled.Equals(TEXT("false"),ESearchCase::IgnoreCase)&&Enabled!=TEXT("0"))Reader.Error(Save,TEXT("SDF automatic camera image saving is unsupported; no files are written by importing a sensor."));
        SaveText(Save,"path",TEXT("camera.save.path"),FString());
    }
    if(auto* Distortion=Reader.Child(E,"distortion"))
    {
        auto& D=Config.Camera.Distortion;
        Num(Distortion,"k1",D.K1);Num(Distortion,"k2",D.K2);Num(Distortion,"k3",D.K3);Num(Distortion,"p1",D.P1);Num(Distortion,"p2",D.P2);
        if(auto* Center=Reader.Child(Distortion,"center")){TArray<double> V;if(Reader.Vector(Center,2,V))D.Center=FVector2D(V[0],V[1]);}
        if(D.K1!=0||D.K2!=0||D.K3!=0||D.P1!=0||D.P2!=0)
        {
            if(Config.Kind==ESimSensorKind::OpticalFlow)
            {
                Reader.Error(Distortion,TEXT("Native optical flow requires undistorted pinhole input. Nonzero Brown distortion on a Classic optical-flow camera is unsupported; remove the distortion or use a separate RGB camera."));
            }
            else
            {
            D.bApplyToImage=Config.Kind==ESimSensorKind::Camera;
            Warn(Distortion,D.bApplyToImage?TEXT("Brown image distortion follows gz-rendering 10 Ogre, including its square lookup and automatic crop. The pinned Ogre2 renderer does not apply this distortion."):
                TEXT("Brown coefficients retained as calibration metadata only. This camera family keeps its native projection; pinned Gazebo does not apply the ordinary Brown image pass here."));
            }
        }
    }
    if(auto* Mode=Reader.Child(E,"segmentation_type"))
    {
        FString Value;Reader.Text(Mode,Value);Value.TrimStartAndEndInline();
        if(Config.Kind!=ESimSensorKind::SegmentationCamera)Reader.Error(Mode,TEXT("segmentation_type requires a segmentation camera."));
        else if(Value==TEXT("semantic"))Config.Segmentation.Mode=ESensorSegmentationMode::Semantic;
        else if(Value==TEXT("instance")||Value==TEXT("panoptic"))Config.Segmentation.Mode=ESensorSegmentationMode::Panoptic;
        else Reader.Error(Mode,TEXT("Unknown segmentation_type."));
    }
    if(auto* Mode=Reader.Child(E,"box_type"))
    {
        FString Value;Reader.Text(Mode,Value);Value.TrimStartAndEndInline();
        if(Config.Kind!=ESimSensorKind::BoundingBoxCamera)Reader.Error(Mode,TEXT("box_type requires a bounding-box camera."));
        else if(Value==TEXT("2d")||Value==TEXT("visible_2d")||Value==TEXT("visible_box_2d"))Config.BoundingBox.Mode=ESensorBoundingBoxMode::Visible2D;
        else if(Value==TEXT("full_2d")||Value==TEXT("full_box_2d"))Config.BoundingBox.Mode=ESensorBoundingBoxMode::Full2D;
        else if(Value==TEXT("3d"))Config.BoundingBox.Mode=ESensorBoundingBoxMode::Oriented3D;
        else Reader.Error(Mode,TEXT("Unknown box_type."));
    }
    if(auto* Lens=Reader.Child(E,"lens"))
    {
        if(auto* K=Reader.Child(Lens,"intrinsics"))
        {
            Config.Camera.bCustomIntrinsics=true;auto& C=Config.Camera.Intrinsics;C.Fx=C.Fy=277;C.Cx=160;C.Cy=120;
            Num(K,"fx",C.Fx);Num(K,"fy",C.Fy);Num(K,"cx",C.Cx);Num(K,"cy",C.Cy);Num(K,"s",C.Skew);
            if(Config.Kind==ESimSensorKind::WideAngleCamera)Reader.Error(K,TEXT("Wide-angle projection uses its lens model, not pinhole intrinsics."));
        }
        if(auto* P=Reader.Child(Lens,"projection"))
        {
            Config.Camera.bCustomProjection=true;auto& C=Config.Camera.Projection;C.Fx=C.Fy=277;C.Cx=160;C.Cy=120;
            Num(P,"p_fx",C.Fx);Num(P,"p_fy",C.Fy);Num(P,"p_cx",C.Cx);Num(P,"p_cy",C.Cy);Num(P,"tx",Config.Camera.ProjectionTx);Num(P,"ty",Config.Camera.ProjectionTy);
            if(Config.Kind==ESimSensorKind::WideAngleCamera)Reader.Error(P,TEXT("Wide-angle projection uses its lens model, not a pinhole projection matrix."));
        }
        if(Config.Kind==ESimSensorKind::WideAngleCamera)
        {
            FString Type=TEXT("stereographic");Str(Lens,"type",Type);
            const TMap<FString,EWideAngleLens> Models={{TEXT("gnomonical"),EWideAngleLens::Gnomonic},{TEXT("stereographic"),EWideAngleLens::Stereographic},{TEXT("equidistant"),EWideAngleLens::Equidistant},{TEXT("equisolid_angle"),EWideAngleLens::EquisolidAngle},{TEXT("orthographic"),EWideAngleLens::Orthographic},{TEXT("custom"),EWideAngleLens::Custom}};
            if(const auto* M=Models.Find(Type))Config.WideAngle.Model=*M;else Reader.Error(Lens,TEXT("Unknown wide-angle lens mapping."));
            Bool(Lens,"scale_to_hfov",Config.WideAngle.bScaleToHorizontalFov);Num(Lens,"cutoff_angle",Config.WideAngle.CutoffAngleRad);Int(Lens,"env_texture_size",Config.WideAngle.EnvironmentSize);
            if(auto* F=Reader.Child(Lens,"custom_function"))
            {
                Num(F,"c1",Config.WideAngle.C1);Num(F,"c2",Config.WideAngle.C2);Num(F,"c3",Config.WideAngle.C3);Num(F,"f",Config.WideAngle.FocalScale);
                FString Fun=TEXT("tan");Str(F,"fun",Fun);
                if(Fun==TEXT("tan"))Config.WideAngle.Function=EWideAngleFunction::Tan;else if(Fun==TEXT("sin"))Config.WideAngle.Function=EWideAngleFunction::Sin;else if(Fun==TEXT("id"))Config.WideAngle.Function=EWideAngleFunction::Identity;else Reader.Error(F,TEXT("Lens fun must be sin, tan or id."));
                if(Type!=TEXT("custom"))Warn(F,TEXT("custom_function is inactive for a named lens model, as in Gazebo."));
            }
        }
        else if(Config.Kind==ESimSensorKind::OpticalFlow)
        {
            FString Type=TEXT("gnomonical");Str(Lens,"type",Type);
            if(Type!=TEXT("gnomonical"))Reader.Error(Lens,TEXT("Classic optical flow requires a pinhole/gnomonical camera, not a wide-angle lens."));
            if(auto* Scale=Reader.Child(Lens,"scale_to_hfov"))
            {
                bool Enabled=false;Reader.Boolean(Scale,Enabled);
                Config.Sdf.Properties.Add(TEXT("camera.lens.scale_to_hfov"),Enabled?TEXT("true"):TEXT("false"));
                Warn(Scale,TEXT("Pinhole flow projection follows camera HFOV or explicit intrinsics; wide-angle scale_to_hfov is metadata."));
            }
            if(Config.Camera.bCustomIntrinsics||Config.Camera.bCustomProjection)
                Warn(Lens,TEXT("Native flow uses effective camera calibration; the Classic plugin derives its estimator focal length only from HFOV."));
        }
        // Non-wide-angle lens mapping fields remain unconsumed: they cannot be
        // silently imported as an effective projection on a pinhole camera.
    }
}
}
