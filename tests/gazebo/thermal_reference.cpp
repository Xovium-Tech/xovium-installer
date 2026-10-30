// Record actual pinned Gazebo thermal camera output, including its renderer quirks.
#include <gz/sensors/ThermalCameraSensor.hh>
#include <gz/sensors/Manager.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/ThermalCamera.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/camera_info.pb.h>
#include <sdf/sdf.hh>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <sstream>
#include <iostream>
struct ThermalObject{std::string key;gz::rendering::VisualPtr visual;double temperature;bool hasTemperature;};
int main(int argc,char** argv)
{
 if(argc!=5)throw std::runtime_error("Expected format, scenario, signature texture and output path");const std::string format=argv[1],mode=argv[2],signature=argv[3];
 auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Ogre2 unavailable");auto scene=engine->CreateScene("thermal_reference");scene->SetBackgroundColor(0,0,0,1);scene->SetAmbientLight(.1,.1,.1);std::vector<ThermalObject> objects;
 auto add=[&](std::string name,gz::math::Vector3d p,double temp,bool tagged,gz::math::Color color){auto v=scene->CreateVisual(name);v->AddGeometry(scene->CreateBox());v->SetLocalPosition(p);if(tagged)v->SetUserData("temperature",temp);auto m=scene->CreateMaterial();m->SetDiffuse(color);m->SetAmbient(color);v->SetMaterial(m);scene->RootVisual()->AddChild(v);objects.push_back({name,v,temp,tagged});return v;};
 auto left=add("left",{4,1.2,0},270.125,true,{0,0,0,1});auto center=add("center",{3,0,0},315.25,true,{.2,.4,.6,1});auto right=add("right",{4,-1.2,0},0,false,{1,1,1,1});
 if(mode=="ambient_colors"){left->SetUserData("temperature",gz::rendering::Variant());center->SetUserData("temperature",gz::rendering::Variant());objects[0].hasTemperature=objects[1].hasTemperature=false;}
 if(mode=="negative"){center->SetUserData("temperature",-20.0);objects[1].temperature=-20;}
 if(mode=="saturation"){center->SetUserData("temperature",4000.0);objects[1].temperature=4000;}
 if(mode=="transparent_heat")center->Material()->SetTransparency(.5);
 if(mode=="transparent_ambient"){right->SetLocalPosition(2,0,0);right->Material()->SetTransparency(.5);}
 if(mode=="occlusion")right->SetLocalPosition(2,0,0);
 if(mode=="near")center->SetLocalPosition(.55,0,0);
 if(mode=="far"){left->SetLocalPosition(25,1.2,0);center->SetLocalPosition(25,0,0);right->SetLocalPosition(25,-1.2,0);}
 const bool sig=mode=="signature"||mode=="signature_change";
 if(sig){center->SetUserData("temperature",signature);center->SetUserData("minTemp",250.f);center->SetUserData("maxTemp",350.f);}
 double resolution=format=="L8"?3.0:.01,ambient=296.15,range=4,minTemp=0,maxTemp=10000;
 if(mode=="resolution")resolution=format=="L8"?1.5:.04;
 if(mode=="default8")resolution=.01;
 if(mode=="clamp"){minTemp=290;maxTemp=310;}
 if(mode=="no_range")range=0;
 double noiseMean=mode=="noise_mean"?.2:0,noiseStd=mode=="noise"?.007:0;
 const gz::math::Pose3d pose=mode=="pose"?gz::math::Pose3d(.2,-.1,.15,.05,-.08,.12):gz::math::Pose3d::Zero;
 std::ostringstream xml;xml<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='thermal' type='thermal_camera'><pose>"<<pose<<"</pose><topic>/xovium_thermal</topic><update_rate>30</update_rate><camera><horizontal_fov>1.0471975511965976</horizontal_fov><image><width>64</width><height>48</height><format>"<<format<<"</format></image><clip><near>.1</near><far>20</far></clip>";
 if(noiseMean||noiseStd)xml<<"<noise><type>gaussian</type><mean>"<<noiseMean<<"</mean><stddev>"<<noiseStd<<"</stddev></noise>";
 if(mode=="intrinsics")xml<<"<lens><intrinsics><fx>70</fx><fy>65</fy><cx>28</cx><cy>20</cy><s>2</s></intrinsics></lens>";
 if(mode=="projection")xml<<"<lens><projection><p_fx>68</p_fx><p_fy>62</p_fy><p_cx>29</p_cx><p_cy>21</p_cy></projection></lens>";
 xml<<"</camera></sensor></link></model></sdf>";sdf::SDFPtr dom(new sdf::SDF);sdf::init(dom);if(!sdf::readString(xml.str(),dom))throw std::runtime_error("SDF parse failed");gz::sensors::Manager manager;auto* sensor=manager.CreateSensor<gz::sensors::ThermalCameraSensor>(dom->Root()->GetElement("model")->GetElement("link")->GetElement("sensor"));if(!sensor)throw std::runtime_error("Sensor creation failed");sensor->SetLinearResolution(resolution);sensor->SetAmbientTemperature(ambient);sensor->SetMinTemperature(minTemp);sensor->SetMaxTemperature(maxTemp);sensor->SetScene(scene);sensor->SetAmbientTemperatureRange(range);
 gz::msgs::Image image;gz::msgs::CameraInfo info;std::mutex mutex;std::condition_variable cv;int ni=0,nk=0;
 auto connection=sensor->ConnectImageCallback([&](const gz::msgs::Image& m){std::lock_guard<std::mutex> l(mutex);image=m;++ni;cv.notify_all();});gz::transport::Node node;std::function<void(const gz::msgs::CameraInfo&)> calibration=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);info=m;++nk;cv.notify_all();};node.Subscribe(sensor->InfoTopic(),calibration);for(int i=0;i<1000&&!sensor->HasInfoConnections();++i)std::this_thread::sleep_for(std::chrono::milliseconds(2));
 std::ofstream out(argv[4]);out<<std::setprecision(17)<<"{\"format\":"<<std::quoted(format)<<",\"mode\":"<<std::quoted(mode)<<",\"sdf\":"<<std::quoted(xml.str())<<",\"noise_mean\":"<<noiseMean<<",\"noise_stddev\":"<<noiseStd<<",\"camera_pose_flu\":["<<pose.X()<<','<<pose.Y()<<','<<pose.Z()<<','<<pose.Roll()<<','<<pose.Pitch()<<','<<pose.Yaw()<<"],\"frames\":[";
 for(int frame=0;frame<3;++frame)
 {
  if(frame>0)
  {
   if(mode=="temperature_change"){const double temp=frame==1?345.5:315.25;center->SetUserData("temperature",temp);objects[1].temperature=temp;}
   if(mode=="motion")center->SetLocalPosition(3,frame==1?100:0,0);
   if(mode=="ambient_change"){ambient=frame==1?310.25:296.15;sensor->SetAmbientTemperature(ambient);}
   if(mode=="range_change"){range=frame==1?20:4;sensor->SetAmbientTemperatureRange(range);}
   if(mode=="resolution_change"){resolution=format=="L8"?(frame==1?1.5:3):(frame==1?.02:.01);sensor->SetLinearResolution(resolution);}
   if(mode=="clamp_change"){minTemp=frame==1?290:0;maxTemp=frame==1?310:10000;sensor->SetMinTemperature(minTemp);sensor->SetMaxTemperature(maxTemp);}
   if(mode=="signature_change"){center->SetUserData("minTemp",frame==1?300.f:250.f);center->SetUserData("maxTemp",frame==1?400.f:350.f);}
  }
  if(!sensor->Update(std::chrono::milliseconds(4000+34*frame)))throw std::runtime_error("Sensor update failed");std::unique_lock<std::mutex> lock(mutex);if(!cv.wait_for(lock,std::chrono::seconds(3),[&]{return ni>frame&&nk>frame;}))throw std::runtime_error("Thermal outputs unavailable");
  auto stamp=[](const auto& m){return m.header().stamp().sec()*1000000000LL+m.header().stamp().nsec();};if(frame)out<<',';out<<"{\"stamp_ns\":"<<stamp(image)<<",\"info_stamp_ns\":"<<stamp(info)<<",\"width\":"<<image.width()<<",\"height\":"<<image.height()<<",\"step\":"<<image.step()<<",\"pixel_format\":"<<image.pixel_format_type()<<",\"resolution\":"<<sensor->ThermalCamera()->LinearResolution()<<",\"ambient\":"<<ambient<<",\"range\":"<<range<<",\"min_temperature\":"<<minTemp<<",\"max_temperature\":"<<maxTemp<<",\"samples\":[";
  const int stride=image.step()/image.width();for(int i=0;i<64*48;++i){if(i)out<<',';unsigned value=static_cast<unsigned char>(image.data()[i*stride]);if(stride==2)value|=static_cast<unsigned char>(image.data()[i*2+1])<<8;out<<value;}out<<"],\"intrinsics\":[";for(int i=0;i<info.intrinsics().k_size();++i){if(i)out<<',';out<<info.intrinsics().k(i);}out<<"],\"objects\":[";
  for(size_t i=0;i<objects.size();++i){if(i)out<<',';const auto& o=objects[i];const auto p=o.visual->WorldPose();const auto col=o.visual->Material()->Diffuse();out<<"{\"key\":"<<std::quoted(o.key)<<",\"temperature\":"<<o.temperature<<",\"has_temperature\":"<<(o.hasTemperature?"true":"false")<<",\"signature\":"<<(sig&&i==1?"true":"false")<<",\"signature_min\":"<<(frame==1&&mode=="signature_change"?300:250)<<",\"signature_max\":"<<(frame==1&&mode=="signature_change"?400:350)<<",\"transparency\":"<<o.visual->Material()->Transparency()<<",\"color\":["<<col.R()<<','<<col.G()<<','<<col.B()<<"],\"pose_flu\":["<<p.X()<<','<<p.Y()<<','<<p.Z()<<','<<p.Roll()<<','<<p.Pitch()<<','<<p.Yaw()<<"]}";}
  out<<"]}";
 }
 out<<"]}\n";connection.reset();node.Unsubscribe(sensor->InfoTopic());manager.Remove(sensor->Id());engine->DestroyScene(scene);gz::rendering::unloadEngine(engine->Name());
}
