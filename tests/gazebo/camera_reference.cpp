// Actual pinned Gazebo CameraSensor/DepthCameraSensor + Ogre2 image and info outputs.
#include <gz/sensors/CameraSensor.hh>
#include <gz/sensors/DepthCameraSensor.hh>
#include <gz/sensors/Manager.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Material.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/camera_info.pb.h>
#include <sdf/sdf.hh>
#include <iostream>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <mutex>
#include <condition_variable>
#include <cmath>
#include <cstring>
#include <thread>
int main(int argc,char** argv)
{
 if(argc!=3)throw std::runtime_error("Expected mode and output file");const std::string mode=argv[1];const bool depth=mode.find("depth")==0;const int width=32,height=24;const bool intrinsics=mode.find("intrinsics")!=std::string::npos,projection=mode.find("projection")!=std::string::npos;const bool distortion=mode.find("distortion")!=std::string::npos;
 const double mean=mode.find("positive")!=std::string::npos?.2:mode.find("negative")!=std::string::npos?-.2:0,stddev=mode.find("noise")!=std::string::npos?.1:0;
 std::string format="R8G8B8";if(mode=="mono8")format="L8";if(mode=="mono16")format="L16";if(mode.find("BAYER_")==0)format=mode;
 auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Ogre2 unavailable");auto scene=engine->CreateScene("camera_reference");scene->SetBackgroundColor(.2,.4,.6,1);scene->SetAmbientLight(1,1,1);
 if(depth&&mode!="depth_empty")
 {
  auto box=scene->CreateVisual();box->AddGeometry(scene->CreateBox());box->SetLocalScale(mode=="depth_near"||mode=="depth_near_edge"?.02:1,100,100);box->SetLocalPosition(mode=="depth_near"?.06:mode=="depth_near_edge"?.105:mode=="depth_far"?30:mode=="depth_far_edge"||mode=="depth_positive_far_edge"?20:mode=="depth_negative_clip"?.65:5,0,0);scene->RootVisual()->AddChild(box);
 }
 std::ostringstream xml;xml<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='camera' type='"<<(depth?"depth_camera":"camera")<<"'><topic>/xovium_camera/image</topic><update_rate>30</update_rate><camera><horizontal_fov>1.0471975511965976</horizontal_fov><image><width>"<<width<<"</width><height>"<<height<<"</height><format>"<<format<<"</format></image><clip><near>0.1</near><far>20</far></clip>";
 if(intrinsics||projection){xml<<"<lens>";if(intrinsics)xml<<"<intrinsics><fx>40</fx><fy>35</fy><cx>13</cx><cy>10</cy><s>2</s></intrinsics>";if(projection)xml<<"<projection><p_fx>38</p_fx><p_fy>36</p_fy><p_cx>14</p_cx><p_cy>11</p_cy><tx>-3</tx><ty>2</ty></projection>";xml<<"</lens>";}
 if(distortion)xml<<"<distortion><k1>-.2</k1><k2>.01</k2><k3>.001</k3><p1>.003</p1><p2>-.004</p2><center>.4 .6</center></distortion>";
 xml<<"<noise><type>gaussian</type><mean>"<<mean<<"</mean><stddev>"<<stddev<<"</stddev></noise></camera></sensor></link></model></sdf>";
 sdf::SDFPtr dom(new sdf::SDF);sdf::init(dom);if(!sdf::readString(xml.str(),dom))throw std::runtime_error("SDF parse failed");auto element=dom->Root()->GetElement("model")->GetElement("link")->GetElement("sensor");
 gz::sensors::Manager manager;gz::sensors::CameraSensor* sensor=depth?manager.CreateSensor<gz::sensors::DepthCameraSensor>(element):manager.CreateSensor<gz::sensors::CameraSensor>(element);if(!sensor)throw std::runtime_error("Camera load failed");sensor->SetScene(scene);
 gz::msgs::Image image;gz::msgs::CameraInfo info;std::mutex mutex;std::condition_variable cv;int infos=0,images=0;std::function<void(const gz::msgs::Image&)> onImage=[&](const auto& m){image=m;++images;};auto connection=depth?static_cast<gz::sensors::DepthCameraSensor*>(sensor)->ConnectImageCallback(onImage):sensor->ConnectImageCallback(onImage);gz::transport::Node node;
 std::function<void(const gz::msgs::CameraInfo&)> cb=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);info=m;++infos;cv.notify_all();};node.Subscribe(sensor->InfoTopic(),cb);
 for(int i=0;i<500&&!sensor->HasInfoConnections();++i)std::this_thread::sleep_for(std::chrono::milliseconds(2));if(!sensor->HasInfoConnections())throw std::runtime_error("Camera info connection missing");
 if(!sensor->Update(std::chrono::milliseconds(4000)))throw std::runtime_error("Camera update failed");{std::unique_lock<std::mutex> l(mutex);if(!cv.wait_for(l,std::chrono::seconds(3),[&]{return infos>0;}))throw std::runtime_error("Camera info missing");}
 if(images!=1)throw std::runtime_error("Camera image callback missing");std::ofstream out(argv[2]);out<<std::setprecision(17)<<"{\"mode\":"<<std::quoted(mode)<<",\"width\":"<<width<<",\"height\":"<<height<<",\"mean\":"<<mean<<",\"stddev\":"<<stddev<<",\"sdf\":"<<std::quoted(xml.str())<<",\"step\":"<<image.step()<<",\"pixel_format\":"<<image.pixel_format_type()<<",\"stamp_ns\":"<<image.header().stamp().sec()*1000000000LL+image.header().stamp().nsec();
 auto arr=[&](const char* name,const auto& values){out<<",\""<<name<<"\":[";for(int i=0;i<values.size();++i){if(i)out<<',';out<<values[i];}out<<']';};{std::lock_guard<std::mutex> l(mutex);arr("intrinsics",info.intrinsics().k());arr("projection",info.projection().p());arr("distortion",info.distortion().k());}
 out<<",\"data\":[";for(size_t i=0;i<image.data().size()/(depth?4:1);++i){if(i)out<<',';if(depth){float f;std::memcpy(&f,image.data().data()+i*4,4);if(std::isfinite(f))out<<f;else out<<std::quoted(std::isnan(f)?"nan":f<0?"-inf":"inf");}else out<<int(static_cast<unsigned char>(image.data()[i]));}out<<']';
 if(stddev>0)
 {
  double sum=0,square=0,cross=0;int64_t count=0;for(int frame=0;frame<1000;++frame){sensor->Update(std::chrono::milliseconds(4034+frame*34));for(int i=0;i<width*height;++i){double value;if(depth){float f;std::memcpy(&f,image.data().data()+i*4,4);value=f-4.5;}else value=static_cast<unsigned char>(image.data()[i*3])/255.;sum+=value;square+=value*value;++count;}}
  out<<",\"noise_stats\":{\"count\":"<<count<<",\"mean\":"<<sum/count<<",\"variance\":"<<square/count-std::pow(sum/count,2)<<'}';
 }
 out<<"}\n";node.Unsubscribe(sensor->InfoTopic());connection.reset();manager.Remove(sensor->Id());engine->DestroyScene(scene);gz::rendering::unloadEngine(engine->Name());
}
