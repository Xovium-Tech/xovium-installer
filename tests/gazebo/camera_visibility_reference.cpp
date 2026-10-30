// Actual pinned gz-rendering 10.0.2 camera passes, including ignored masks.
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/DepthCamera.hh>
#include <gz/rendering/ThermalCamera.hh>
#include <gz/rendering/SegmentationCamera.hh>
#include <gz/rendering/BoundingBoxCamera.hh>
#include <gz/rendering/BoundingBox.hh>
#include <gz/rendering/WideAngleCamera.hh>
#include <gz/rendering/CameraLens.hh>
#include <gz/rendering/ogre2/Ogre2WideAngleCamera.hh>
#include <OgreVisibilityFlags.h>
#include <fstream>
#include <iomanip>
#include <cstring>

int main(int argc,char** argv)
{
    if(argc!=3)throw std::runtime_error("Expected family and output file");const std::string mode=argv[1];
    auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Ogre2 unavailable");
    auto scene=engine->CreateScene("visibility");scene->SetBackgroundColor(.05,.07,.09,1);scene->SetAmbientLight(1,1,1);
    auto box=[&](const char* name,double x,int label,uint32_t flags,gz::math::Color color,double temperature)
    {
        auto v=scene->CreateVisual(name);v->AddGeometry(scene->CreateBox());v->SetLocalPosition(x,0,0);v->SetLocalScale(1,20,20);v->SetUserData("label",label);v->SetUserData("temperature",temperature);v->SetVisibilityFlags(flags);
        auto material=scene->CreateMaterial();material->SetAmbient(0,0,0);material->SetDiffuse(0,0,0);material->SetEmissive(color);v->SetMaterial(material);scene->RootVisual()->AddChild(v);return v;
    };
    auto front=box("front",3,11,1,{.8,.02,.01},320),back=box("back",6,22,2,{.01,.02,.8},280);
    gz::rendering::CameraPtr camera;gz::common::ConnectionPtr connection,cloudConnection;
    std::vector<double> values;std::vector<uint32_t> labels;std::vector<float> cloud;unsigned channels=0;std::string format;int callbacks=0;
    if(mode=="rgb")camera=scene->CreateCamera();
    else if(mode=="depth"||mode=="rgbd")
    {
        auto c=scene->CreateDepthCamera();camera=c;
        connection=c->ConnectNewDepthFrame([&](const float* p,unsigned w,unsigned h,unsigned n,const auto& f){values.assign(p,p+w*h*n);channels=n;format=f;++callbacks;});
        if(mode=="rgbd")cloudConnection=c->ConnectNewRgbPointCloud([&](const float* p,unsigned w,unsigned h,unsigned n,const auto&){cloud.assign(p,p+w*h*n);});
    }
    else if(mode=="thermal")
    {
        auto c=scene->CreateThermalCamera();camera=c;c->SetAmbientTemperature(250);c->SetAmbientTemperatureRange(0);c->SetHeatSourceTemperatureRange(0);c->SetLinearResolution(.01);
        connection=c->ConnectNewThermalFrame([&](const uint16_t* p,unsigned w,unsigned h,unsigned n,const auto& f){values.assign(p,p+w*h*n);channels=n;format=f;++callbacks;});
    }
    else if(mode=="segmentation")
    {
        auto c=scene->CreateSegmentationCamera();camera=c;c->SetSegmentationType(gz::rendering::SegmentationType::ST_SEMANTIC);c->SetBackgroundLabel(0);c->EnableColoredMap(false);
        connection=c->ConnectNewSegmentationFrame([&](const uint8_t* p,unsigned w,unsigned h,unsigned n,const auto& f){values.assign(p,p+w*h*n);channels=n;format=f;++callbacks;});
    }
    else if(mode=="boxes")
    {
        auto c=scene->CreateBoundingBoxCamera();camera=c;c->SetBoundingBoxType(gz::rendering::BoundingBoxType::BBT_VISIBLEBOX2D);
        connection=c->ConnectNewBoundingBoxes([&](const auto& boxes){labels.clear();for(const auto& b:boxes)labels.push_back(b.Label());++callbacks;});
    }
    else if(mode=="wide")
    {
        auto c=scene->CreateWideAngleCamera();camera=c;gz::rendering::CameraLens lens;lens.SetType(gz::rendering::MFT_GNOMONIC);lens.SetScaleToHFOV(true);c->SetLens(lens);std::dynamic_pointer_cast<gz::rendering::Ogre2WideAngleCamera>(c)->SetEnvTextureSize(64);
        connection=c->ConnectNewWideAngleFrame([&](const uint8_t* p,unsigned w,unsigned h,unsigned n,const auto& f){values.assign(p,p+w*h*n);channels=n;format=f;++callbacks;});
    }
    if(!camera)throw std::runtime_error("Unsupported camera family");scene->RootVisual()->AddChild(camera);camera->SetImageWidth(32);camera->SetImageHeight(24);camera->SetAspectRatio(32./24);camera->SetHFOV(1.0471975511965976);camera->SetNearClipPlane(.1);camera->SetFarClipPlane(20);camera->SetAntiAliasing(0);camera->SetImageFormat(mode=="thermal"?gz::rendering::PF_L16:gz::rendering::PF_R8G8B8);
    std::ofstream out(argv[2]);out<<std::setprecision(17)<<"{\"family\":"<<std::quoted(mode)<<",\"ogre_usable_bits\":"<<Ogre::VisibilityFlags::RESERVED_VISIBILITY_FLAGS<<",\"frames\":[";
    const uint32_t masks[]{0xffffffffu,1,2,0,0x80000000u,0x00100000u,3,1,0x80000000u,0x00100000u,0x20000000u};
    for(int frame=0;frame<11;++frame)
    {
        if(frame==7){front->SetVisibilityFlags(2);back->SetVisibilityFlags(1);}
        if(frame>=8){front->SetVisibilityFlags(masks[frame]);back->SetVisibilityFlags(2);}
        camera->SetVisibilityMask(masks[frame]);const int before=callbacks;
        if(mode=="rgb"){auto image=camera->CreateImage();camera->Capture(image);const auto* p=image.Data<unsigned char>();values.assign(p,p+32*24*3);channels=3;format="RGB_INT8";++callbacks;}
        else camera->Update();
        if(callbacks!=before+1)throw std::runtime_error("Expected fresh camera callback");
        if(frame)out<<',';out<<"{\"mask\":"<<masks[frame]<<",\"front_flags\":"<<front->VisibilityFlags()<<",\"back_flags\":"<<back->VisibilityFlags()<<",\"channels\":"<<channels<<",\"format\":"<<std::quoted(format)<<",\"center\":[";
        for(unsigned c=0;c<channels;++c){if(c)out<<',';double v=values[(12*32+16)*channels+c];if(std::isfinite(v))out<<v;else out<<std::quoted(std::isnan(v)?"nan":v>0?"inf":"-inf");}out<<"],\"labels\":[";
        for(size_t i=0;i<labels.size();++i){if(i)out<<',';out<<labels[i];}out<<']';
        if(!cloud.empty()){uint32_t packed;std::memcpy(&packed,&cloud[(12*32+16)*4+3],4);out<<",\"cloud_rgb\":["<<((packed>>24)&255)<<','<<((packed>>16)&255)<<','<<((packed>>8)&255)<<']';}
        out<<'}';
    }
    out<<"]}\n";connection.reset();cloudConnection.reset();camera.reset();engine->DestroyScene(scene);gz::rendering::unloadEngine(engine->Name());
}
