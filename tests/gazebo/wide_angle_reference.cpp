// Actual gz-sensors 10.1.1 / gz-rendering 10.0.2 wide-angle images and lens projection.
#include <gz/sensors/WideAngleCameraSensor.hh>
#include <gz/sensors/Manager.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/WideAngleCamera.hh>
#include <gz/rendering/CameraLens.hh>
#include <gz/rendering/ogre2/Ogre2WideAngleCamera.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/camera_info.pb.h>
#include <sdf/sdf.hh>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <sstream>
#include <cmath>
#include <iostream>
struct Marker{gz::rendering::VisualPtr visual;gz::math::Color color;};
int main(int argc,char** argv)
{
 if(argc!=3)throw std::runtime_error("Expected scenario and output path");const std::string mode=argv[1];
 auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Ogre2 unavailable");auto scene=engine->CreateScene("wide_reference");scene->SetBackgroundColor(.2,.4,.6,1);scene->SetAmbientLight(1,1,1);std::vector<Marker> markers;
 const bool empty=mode=="empty"||mode=="noise"||mode=="mean"||mode=="mono8"||mode=="mono16";
 if(!empty)for(int i=0;i<13;++i)
 {
  const double yaw=(mode=="fov220"&&(i==0||i==8)?(i-4)*.4375:(i<9?(i-4)*.5:0)),pitch=mode=="fov300"&&(i==9||i==12)?(i==9?-2:2):i<9?0:(i-10.5)*.5,radius=mode=="far"?30:mode=="near"?.07:3;
  auto v=scene->CreateVisual("marker"+std::to_string(i));v->AddGeometry(scene->CreateBox());v->SetLocalScale(.22,.22,.22);v->SetLocalPosition(radius*std::cos(yaw)*std::cos(pitch),radius*std::sin(yaw)*std::cos(pitch),radius*std::sin(pitch));
  gz::math::Color color(i%3==0?1:.05,i%3==1?1:.05,i%3==2?1:.05,1);auto mat=scene->CreateMaterial();mat->SetDiffuse(color);mat->SetAmbient(color);mat->SetEmissive(color);mat->SetLightingEnabled(false);v->SetMaterial(mat);scene->RootVisual()->AddChild(v);markers.push_back({v,color});
 }
 int width=mode=="odd"?65:64,height=(mode=="square"||mode=="fov300")?64:mode=="odd"?49:48;
 const std::string format=mode=="mono8"?"L8":mode=="mono16"?"L16":"R8G8B8";
 std::string type="stereographic",fun="tan";double c1=1.05,c2=4,c3=0,f=1,hfov=2.6,cutoff=M_PI/2;bool scale=true;int env=512;
 if(mode=="gnomonic"||mode=="equidistant"||mode=="equisolid_angle"||mode=="orthographic")type=mode;
 if(mode=="gnomonic")hfov=2.0;
 if(mode=="custom_tan"||mode=="custom_sin"||mode=="custom_identity"||mode=="scale_off"||mode=="ignored_sdf")type="custom";
 if(mode=="custom_sin"){fun="sin";c1=1.3;c2=2.1;c3=.1;}
 if(mode=="custom_identity"){fun="id";c1=.9;c2=1.2;c3=-.05;}
 if(mode=="scale_off"||mode=="ignored_sdf"){scale=false;f=.8;cutoff=1.1;env=64;}
 if(mode=="cutoff")cutoff=.9;if(mode=="env64")env=64;
 if(mode=="fov220"){hfov=220*M_PI/180;cutoff=115*M_PI/180;}
 if(mode=="fov300"){hfov=300*M_PI/180;cutoff=175*M_PI/180;}
 const double mean=mode=="mean"?.2:0,stddev=mode=="noise"?.1:0;
 const gz::math::Pose3d pose=mode=="pose"?gz::math::Pose3d(.2,-.1,.15,.05,-.08,.12):gz::math::Pose3d::Zero;
 std::ostringstream xml;xml<<std::setprecision(17)<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='wide' type='wide_angle_camera'><pose>"<<pose<<"</pose><topic>/xovium_wide</topic><update_rate>30</update_rate><camera><horizontal_fov>"<<hfov<<"</horizontal_fov><image><width>"<<width<<"</width><height>"<<height<<"</height><format>"<<format<<"</format></image><clip><near>.1</near><far>20</far></clip><lens><type>"<<type<<"</type><scale_to_hfov>"<<(scale?"true":"false")<<"</scale_to_hfov><cutoff_angle>"<<cutoff<<"</cutoff_angle><env_texture_size>"<<env<<"</env_texture_size><custom_function><c1>"<<c1<<"</c1><c2>"<<c2<<"</c2><c3>"<<c3<<"</c3><f>"<<f<<"</f><fun>"<<fun<<"</fun></custom_function>";
 if(mode=="intrinsics")xml<<"<intrinsics><fx>70</fx><fy>65</fy><cx>28</cx><cy>20</cy><s>2</s></intrinsics>";
 xml<<"</lens>";if(mode=="distortion")xml<<"<distortion><k1>-.2</k1><k2>.01</k2><k3>.001</k3><p1>.003</p1><p2>-.004</p2><center>.4 .6</center></distortion>";
 if(mean||stddev)xml<<"<noise><type>gaussian</type><mean>"<<mean<<"</mean><stddev>"<<stddev<<"</stddev></noise>";xml<<"</camera></sensor></link></model></sdf>";
 sdf::SDFPtr dom(new sdf::SDF);sdf::init(dom);if(!sdf::readString(xml.str(),dom))throw std::runtime_error("SDF parse failed");gz::sensors::Manager manager;auto* sensor=manager.CreateSensor<gz::sensors::WideAngleCameraSensor>(dom->Root()->GetElement("model")->GetElement("link")->GetElement("sensor"));if(!sensor)throw std::runtime_error("Sensor creation failed");sensor->SetScene(scene);auto camera=sensor->WideAngleCamera();
 const bool rendererOverrides=mode!="ignored_sdf";
 if(rendererOverrides){gz::rendering::CameraLens lens(camera->Lens());lens.SetScaleToHFOV(scale);lens.SetCutOffAngle(cutoff);camera->SetLens(lens);std::dynamic_pointer_cast<gz::rendering::Ogre2WideAngleCamera>(camera)->SetEnvTextureSize(env);}
 gz::msgs::Image image;gz::msgs::CameraInfo info;std::mutex mutex;std::condition_variable cv;int ni=0,nk=0;
 auto connection=sensor->ConnectImageCallback([&](const auto& m){std::lock_guard<std::mutex> l(mutex);image=m;++ni;cv.notify_all();});gz::transport::Node node;std::function<void(const gz::msgs::CameraInfo&)> onInfo=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);info=m;++nk;cv.notify_all();};node.Subscribe(sensor->InfoTopic(),onInfo);for(int i=0;i<1000&&!sensor->HasInfoConnections();++i)std::this_thread::sleep_for(std::chrono::milliseconds(2));
 std::ofstream out(argv[2]);out<<std::setprecision(17)<<"{\"mode\":"<<std::quoted(mode)<<",\"sdf\":"<<std::quoted(xml.str())<<",\"renderer_overrides\":"<<(rendererOverrides?"true":"false")<<",\"noise_mean\":"<<mean<<",\"noise_stddev\":"<<stddev<<",\"frames\":[";
 for(int frame=0;frame<3;++frame)
 {
  if(frame){gz::rendering::CameraLens lens(camera->Lens());if(mode=="lens_change")lens.SetType(frame==1?gz::rendering::MFT_EQUIDISTANT:gz::rendering::MFT_STEREOGRAPHIC);if(mode=="cutoff_change")lens.SetCutOffAngle(frame==1?.7:M_PI/2);camera->SetLens(lens);if(mode=="fov_change")camera->SetHFOV(frame==1?2.0:2.6);if(mode=="motion")camera->SetLocalPosition(frame==1?gz::math::Vector3d(.5,.2,.1):gz::math::Vector3d::Zero);}
  if(!sensor->Update(std::chrono::milliseconds(4000+34*frame)))throw std::runtime_error("Update failed");std::unique_lock<std::mutex> lock(mutex);if(!cv.wait_for(lock,std::chrono::seconds(3),[&]{return ni>frame&&nk>frame;}))throw std::runtime_error("Output missing");
  const auto& lens=camera->Lens();auto stamp=[](const auto& m){return m.header().stamp().sec()*1000000000LL+m.header().stamp().nsec();};if(frame)out<<',';out<<"{\"stamp_ns\":"<<stamp(image)<<",\"info_stamp_ns\":"<<stamp(info)<<",\"width\":"<<image.width()<<",\"height\":"<<image.height()<<",\"step\":"<<image.step()<<",\"pixel_format\":"<<image.pixel_format_type()<<",\"hfov\":"<<camera->HFOV().Radian()<<",\"env_size\":"<<std::dynamic_pointer_cast<gz::rendering::Ogre2WideAngleCamera>(camera)->EnvTextureSize()<<",\"lens\":{\"type\":"<<int(lens.Type())<<",\"c1\":"<<lens.C1()<<",\"c2\":"<<lens.C2()<<",\"c3\":"<<lens.C3()<<",\"f\":"<<lens.F()<<",\"fun\":"<<int(lens.AngleFunction())<<",\"scale\":"<<(lens.ScaleToHFOV()?"true":"false")<<",\"cutoff\":"<<lens.CutOffAngle()<<"},\"bytes\":[";
  for(size_t i=0;i<image.data().size();++i){if(i)out<<',';out<<int(static_cast<unsigned char>(image.data()[i]));}out<<"],\"intrinsics\":[";for(int i=0;i<info.intrinsics().k_size();++i){if(i)out<<',';out<<info.intrinsics().k(i);}out<<"],\"distortion\":[";for(int i=0;i<info.distortion().k_size();++i){if(i)out<<',';out<<info.distortion().k(i);}out<<"],\"pose_flu\":[";const auto p=camera->WorldPose();out<<p.X()<<','<<p.Y()<<','<<p.Z()<<','<<p.Roll()<<','<<p.Pitch()<<','<<p.Yaw()<<"],\"markers\":[";
  for(size_t i=0;i<markers.size();++i){if(i)out<<',';const auto& m=markers[i];const auto pos=m.visual->WorldPosition(),projected=camera->Project3d(pos);out<<"{\"position_flu\":["<<pos.X()<<','<<pos.Y()<<','<<pos.Z()<<"],\"color\":["<<m.color.R()<<','<<m.color.G()<<','<<m.color.B()<<"],\"projected\":["<<projected.X()<<','<<projected.Y()<<','<<projected.Z()<<"]}";}
  out<<"]}";
 }
 out<<"]";
 if(stddev>0)
 {
  double sum=0,square=0;long long count=0;
  for(int sample=0;sample<128;++sample)
  {
   if(!sensor->Update(std::chrono::milliseconds(4102+34*sample)))throw std::runtime_error("Noise sample update failed");
   std::unique_lock<std::mutex> lock(mutex);if(!cv.wait_for(lock,std::chrono::seconds(3),[&]{return ni>sample+3&&nk>sample+3;}))throw std::runtime_error("Noise sample output missing");
   for(size_t i=0;i<image.data().size();i+=3){const double v=static_cast<unsigned char>(image.data()[i])/255.;sum+=v;square+=v*v;++count;}
  }
  out<<",\"noise_stats\":{\"frames\":128,\"samples\":"<<count<<",\"mean\":"<<sum/count<<",\"variance\":"<<square/count-(sum/count)*(sum/count)<<"}";
 }
 out<<"}\n";connection.reset();node.Unsubscribe(sensor->InfoTopic());camera.reset();manager.Remove(sensor->Id());engine->DestroyScene(scene);gz::rendering::unloadEngine(engine->Name());
}
