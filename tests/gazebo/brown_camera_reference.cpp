// Execute the installed, pinned gz-sensors CameraSensor and gz-rendering Ogre
// distortion pass. Read its actual GPU map and images; no recreated algorithm.
#include <gz/sensors/CameraSensor.hh>
#include <gz/sensors/Manager.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/ogre/OgreCamera.hh>
#include <gz/rendering/ogre/OgreDistortionPass.hh>
#include <OgreTextureManager.h>
#include <OgreHardwarePixelBuffer.h>
#include <sdf/sdf.hh>
#include <fstream>
#include <iomanip>
#include <sstream>

int main(int argc,char** argv)
{
    if(argc!=3)throw std::runtime_error("Expected case and output file");
    const std::string mode=argv[1];const int width=mode=="portrait"?48:64,height=mode=="portrait"?64:mode=="square"?64:48;
    const double fov=1.0471975511965976;
    const double k1=mode=="pincushion"?.3:mode=="tangential"?0:-.2,k2=.01,k3=.001,p1=mode=="tangential"?.08:.003,p2=mode=="tangential"?-.06:-.004;
    const gz::math::Vector2d center=mode=="offcenter"?gz::math::Vector2d(.35,.6):gz::math::Vector2d(.5,.5);
    auto* engine=gz::rendering::engine("ogre");if(!engine)throw std::runtime_error("Ogre unavailable");
    auto scene=engine->CreateScene("brown_reference");scene->SetBackgroundColor(.03,.05,.08,1);scene->SetAmbientLight(1,1,1);
    for(int row=0;row<9;++row)for(int col=0;col<13;++col)
    {
        auto box=scene->CreateVisual();box->AddGeometry(scene->CreateBox());box->SetLocalScale(.02,.5,.5);box->SetLocalPosition(5,(col-6)*.5,(row-4)*.5);
        auto material=scene->CreateMaterial();material->SetLightingEnabled(false);material->SetAmbient((col%3+1)/4.,(row%3+1)/4.,((row+col)%3+1)/4.);material->SetDiffuse(material->Ambient());box->SetMaterial(material);scene->RootVisual()->AddChild(box);
    }
    gz::sensors::Manager manager;
    auto make=[&](bool distorted)
    {
        std::ostringstream xml;xml<<std::setprecision(17)<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='"<<(distorted?"brown":"plain")<<"' type='camera'><camera><horizontal_fov>"<<fov<<"</horizontal_fov><image><width>"<<width<<"</width><height>"<<height<<"</height><format>R8G8B8</format><anti_aliasing>0</anti_aliasing></image><clip><near>.1</near><far>20</far></clip>";
        if(distorted)xml<<"<distortion><k1>"<<k1<<"</k1><k2>"<<k2<<"</k2><k3>"<<k3<<"</k3><p1>"<<p1<<"</p1><p2>"<<p2<<"</p2><center>"<<center.X()<<' '<<center.Y()<<"</center></distortion>";
        xml<<"</camera></sensor></link></model></sdf>";
        sdf::SDFPtr dom(new sdf::SDF);sdf::init(dom);if(!sdf::readString(xml.str(),dom))throw std::runtime_error("SDF parse failed");
        auto* sensor=manager.CreateSensor<gz::sensors::CameraSensor>(dom->Root()->GetElement("model")->GetElement("link")->GetElement("sensor"));
        if(!sensor)throw std::runtime_error("Camera creation failed");sensor->SetScene(scene);return sensor;
    };
    auto* plain=make(false);auto* brown=make(true);gz::msgs::Image original,distorted;
    auto originalConnection=plain->ConnectImageCallback([&](const auto& m){original=m;});auto distortedConnection=brown->ConnectImageCallback([&](const auto& m){distorted=m;});
    if(!plain->Update(std::chrono::seconds(4))||!brown->Update(std::chrono::seconds(4))||original.data().empty()||distorted.data().empty())throw std::runtime_error("Image capture failed");
    Ogre::Texture* map=nullptr;auto it=Ogre::TextureManager::getSingleton().getResourceIterator();
    while(it.hasMoreElements()){auto item=it.getNext();if(item->getName().find("_distortionTex")!=std::string::npos){if(map)throw std::runtime_error("Ambiguous map");map=dynamic_cast<Ogre::Texture*>(item.get());}}
    if(!map)throw std::runtime_error("Actual Ogre distortion map missing");
    const auto size=map->getWidth();std::vector<float> values(size*size*3);map->getBuffer()->blitToMemory(Ogre::PixelBox(size,size,1,Ogre::PF_FLOAT32_RGB,values.data()));
    auto* camera=dynamic_cast<gz::rendering::OgreCamera*>(brown->RenderingCamera().get())->Camera();
    const double mapFov=height>width?camera->getFOVy().valueRadians():camera->getFOVy().valueRadians()*camera->getAspectRatio();const double focal=size/(2*std::tan(mapFov/2));
    auto distort=[&](double x,double y){return gz::rendering::OgreDistortionPass::Distort({x,y},center,k1,k2,k3,p1,p2,size,focal);};
    auto crop=gz::math::Vector2d(1,1);if(k1<0){auto scale=distort(1,1)-distort(0,0);if(scale.X()>=1.e-7&&scale.Y()>=1.e-7)crop=scale;}
    std::ofstream out(argv[2]);out<<std::setprecision(17)<<"{\"mode\":"<<std::quoted(mode)<<",\"width\":"<<width<<",\"height\":"<<height<<",\"hfov\":"<<fov<<",\"map_size\":"<<size<<",\"focal\":"<<focal<<",\"coefficients\":["<<k1<<','<<k2<<','<<k3<<','<<p1<<','<<p2<<"],\"center\":["<<center.X()<<','<<center.Y()<<"],\"crop\":["<<crop.X()<<','<<crop.Y()<<"],\"map\":[";
    for(size_t i=0;i<size*size;++i){if(i)out<<',';out<<'['<<values[i*3]<<','<<values[i*3+1]<<']';}out<<"],\"forward\":[";
    for(int y=0;y<=8;++y)for(int x=0;x<=8;++x){if(x||y)out<<',';auto p=distort(x/8.,y/8.);out<<'['<<p.X()<<','<<p.Y()<<']';}out<<']';
    auto image=[&](const char* name,const auto& m){out<<",\""<<name<<"\":[";for(size_t i=0;i<m.data().size();++i){if(i)out<<',';out<<int(static_cast<unsigned char>(m.data()[i]));}out<<']';};
    image("plain",original);image("distorted",distorted);out<<"}\n";
    originalConnection.reset();distortedConnection.reset();manager.Remove(plain->Id());manager.Remove(brown->Id());engine->DestroyScene(scene);gz::rendering::unloadEngine(engine->Name());
}
