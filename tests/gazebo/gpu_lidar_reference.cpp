// Execute unmodified pinned GpuLidarSensor/Ogre2, transport, and render callbacks.
#include <gz/sensors/GpuLidarSensor.hh>
#include <gz/sensors/Manager.hh>
#include <gz/sensors/config.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/GpuRays.hh>
#include <gz/rendering/ogre2/Ogre2RenderEngine.hh>
#include <OgreRoot.h>
#include <OgreRenderSystem.h>
#include <OgreTextureGpuManager.h>
#include <OgreTextureGpu.h>
#include <OgreImage2.h>
#include <OgreTextureBox.h>
#include <OgreMaterialManager.h>
#include <OgreMaterial.h>
#include <OgreTechnique.h>
#include <OgrePass.h>
#include <OgreTextureUnitState.h>
#include <OgreHlmsSamplerblock.h>
#include <gz/math/Rand.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <sdf/sdf.hh>
#include <sys/resource.h>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <cstring>
#include <cmath>
#include <iostream>
using V=gz::math::Vector3d;using P=gz::math::Pose3d;
void Num(std::ostream& o,double x){if(std::isnan(x))o<<"\"nan\"";else if(std::isinf(x))o<<(x<0?"\"-inf\"":"\"inf\"");else o<<x;}
void Vec(std::ostream& o,const V& v){o<<'['<<v.X()<<','<<-v.Y()<<','<<-v.Z()<<']';}
void Pose(std::ostream& o,const P& p){o<<'['<<p.X()<<','<<-p.Y()<<','<<-p.Z()<<','<<p.Rot().X()<<','<<-p.Rot().Y()<<','<<-p.Rot().Z()<<','<<p.Rot().W()<<']';}
struct Object{P pose;V size;double retro=0;unsigned mask=0xffffffffu;gz::rendering::VisualPtr visual;};
int main(int argc,char** argv)
{
 rlimit limit{0,0};setrlimit(RLIMIT_CORE,&limit);
 if(argc!=3)throw std::runtime_error("Expected scenario and output file");const std::string mode=argv[1];
 int h=31,v=5;double hmin=-.7,hmax=.7,vmin=-.2,vmax=.2,rmin=.1,rmax=10,hres=1,vres=1;unsigned mask=0xffffffffu;
 P pose;std::string noise;bool collectNoise=false;std::vector<Object> objects{{{4,0,0,0,0,0},{.2,10,10}}};
 if(mode=="empty"||mode=="noise_empty")objects.clear();
 if(mode=="box")objects={{{4,0,0,0,0,0},{1,2,1}}};
 if(mode=="occlusion")objects={{{4,0,0,0,0,0},{1,3,2}},{{2,0,0,0,0,0},{.5,1,.5}}};
 if(mode=="rotated_mount")pose=P(1,-1,.2,.1,.2,.4);
 if(mode=="moved_mount")pose=P(.5,-.2,.1,0,0,0);
 if(mode=="inside"){pose=P(4,0,0,0,0,0);objects={{{4,0,0,0,0,0},{1,2,1}}};}
 if(mode=="near_occluder"){rmin=2;objects.push_back({{1,0,0,0,0,0},{.2,10,10}});}
 if(mode=="near_small"){rmin=2;objects.push_back({{1,0,0,0,0,0},{.2,.2,.2}});}
 if(mode=="near_straddle"){rmin=2;objects={{{2,0,0,0,0,0},{.4,4,4}},{{4,0,0,0,0,0},{.2,10,10}}};}
 if(mode=="near_tilt"){rmin=2;objects={{{2,0,0,0,.4,.2},{.2,4,4}},{{4,0,0,0,0,0},{.2,10,10}}};}
 if(mode=="far")objects={{{12,0,0,0,0,0},{.2,10,10}}};
 if(mode=="far_boundary")objects={{{10.1,0,0,0,0,0},{.2,10,10}}};
 if(mode=="far_wall")objects={{{8,0,0,0,0,0},{.2,10,10}}};
 if(mode=="panorama"||mode=="full_sphere"||mode=="seams")
 {
  h=mode=="seams"?73:181;hmin=-M_PI;hmax=M_PI;v=mode=="full_sphere"?17:3;vmin=mode=="full_sphere"?-M_PI/2:-.2;vmax=-vmin;objects.clear();
  for(int i=0;i<8;++i){const double a=i*M_PI/4;objects.push_back({{4*std::cos(a),4*std::sin(a),0,0,0,a},{.2,2,2},100.*i});}
  objects.push_back({{0,0,4,0,0,0},{2,2,.2},800});objects.push_back({{0,0,-4,0,0,0},{2,2,.2},900});
 }
 if(mode=="single"){h=v=1;hmin=hmax=vmin=vmax=0;}
 if(mode=="one_row_bounds"){v=1;vmin=-.2;vmax=.4;}
 if(mode=="one_column_bounds"){h=1;hmin=.3;hmax=.8;}
 if(mode=="zero_span"){hmin=hmax=.3;vmin=vmax=.1;}
 if(mode=="dense"){h=720;v=16;}
 if(mode=="resolution_half")hres=.5;
 if(mode=="resolution_vertical_half")vres=.5;
 if(mode=="resolution_double")hres=2;
 if(mode=="resolution_vertical_double")vres=2;
 if(mode=="retro_zero"||mode=="retro_negative"||mode=="retro_fractional"||mode=="retro_saturated")objects[0].retro=mode=="retro_negative"?-10:mode=="retro_fractional"?123.456:mode=="retro_saturated"?4000:0;
 if(mode=="retro_occlusion"){objects[0].retro=50;objects.push_back({{2,0,0,0,0,0},{.5,1,1},1200});}
 if(mode=="visibility") {mask=2;objects[0].mask=1;objects.push_back({{2,0,0,0,0,0},{.5,1,1},700,2});}
 if(mode=="gaussian"||mode=="noise_empty"||mode=="clamped_noise"||mode=="bias"||mode=="bias_stddev_only"||mode=="dynamic_zero_dt")
 {
  collectNoise=true;std::string params="<mean>.03</mean><stddev>.1</stddev>";
  if(mode=="clamped_noise")params="<stddev>5</stddev>";
  if(mode=="bias")params="<stddev>.1</stddev><bias_mean>.4</bias_mean>";
  if(mode=="bias_stddev_only")params="<bias_stddev>.2</bias_stddev>";
  if(mode=="dynamic_zero_dt")params="<dynamic_bias_stddev>.1</dynamic_bias_stddev><dynamic_bias_correlation_time>10</dynamic_bias_correlation_time>";
  noise="<noise><type>gaussian</type>"+params+"</noise>";
 }
 if(mode=="unsupported_quantized")noise="<noise><type>gaussian_quantized</type><stddev>1</stddev><precision>.1</precision></noise>";
 auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Ogre2 unavailable");auto scene=engine->CreateScene("gpu_lidar_reference");scene->SetAmbientLight(1,1,1);
 for(size_t i=0;i<objects.size();++i)
 {
  auto& o=objects[i];o.visual=scene->CreateVisual("target"+std::to_string(i));o.visual->AddGeometry(scene->CreateBox());o.visual->SetLocalScale(o.size);o.visual->SetLocalPose(o.pose);o.visual->SetUserData("laser_retro",o.retro);o.visual->SetVisibilityFlags(o.mask);
  auto material=scene->CreateMaterial();material->SetAmbient(.5,.5,.5,1);material->SetDiffuse(.5,.5,.5,1);o.visual->SetMaterial(material);scene->RootVisual()->AddChild(o.visual);
 }
 std::ostringstream xml;xml<<std::setprecision(17)<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='gpu-lidar' type='gpu_lidar'><pose>"<<pose<<"</pose><topic>/xovium_gpu_lidar</topic><frame_id>gpu-lidar-frame</frame_id><update_rate>20</update_rate><lidar><scan><horizontal><samples>"<<h<<"</samples><resolution>"<<hres<<"</resolution><min_angle>"<<hmin<<"</min_angle><max_angle>"<<hmax<<"</max_angle></horizontal><vertical><samples>"<<v<<"</samples><resolution>"<<vres<<"</resolution><min_angle>"<<vmin<<"</min_angle><max_angle>"<<vmax<<"</max_angle></vertical></scan><range><min>"<<rmin<<"</min><max>"<<rmax<<"</max><resolution>.01</resolution></range><visibility_mask>"<<mask<<"</visibility_mask>"<<noise<<"</lidar></sensor></link></model></sdf>";
 sdf::SDFPtr doc(new sdf::SDF);sdf::init(doc);if(!sdf::readString(xml.str(),doc))throw std::runtime_error("SDF failed");gz::math::Rand::Seed(1234);gz::sensors::Manager manager;auto* sensor=manager.CreateSensor<gz::sensors::GpuLidarSensor>(doc->Root()->GetElement("model")->GetElement("link")->GetElement("sensor"));if(!sensor)throw std::runtime_error("Sensor load failed");sensor->SetScene(scene);auto rays=sensor->GpuRays();
 gz::transport::Node node;std::mutex mutex;std::condition_variable cv;gz::msgs::LaserScan scan;gz::msgs::PointCloudPacked cloud;int scans=0,clouds=0,rawFrames=0;std::vector<float> raw;unsigned rawWidth=0,rawHeight=0,rawChannels=0;
 std::function<void(const gz::msgs::LaserScan&)> scanCb=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);scan=m;++scans;cv.notify_all();};std::function<void(const gz::msgs::PointCloudPacked&)> cloudCb=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);cloud=m;++clouds;cv.notify_all();};node.Subscribe("/xovium_gpu_lidar",scanCb);node.Subscribe("/xovium_gpu_lidar/points",cloudCb);
 for(int i=0;i<1000&&!sensor->gz::sensors::Lidar::HasConnections();++i)std::this_thread::sleep_for(std::chrono::milliseconds(2));std::this_thread::sleep_for(std::chrono::milliseconds(100));
 auto connection=sensor->ConnectNewLidarFrame([&](const float* data,unsigned w,unsigned height,unsigned channels,const std::string&){std::lock_guard<std::mutex> l(mutex);raw.assign(data,data+w*height*channels);rawWidth=w;rawHeight=height;rawChannels=channels;++rawFrames;});
 std::ofstream out(argv[2]);out<<std::setprecision(17)<<"{\"mode\":"<<std::quoted(mode)<<",\"gz_sensors_version\":"<<std::quoted(GZ_SENSORS_VERSION_FULL)<<",\"sdf\":"<<std::quoted(xml.str())<<",\"h\":"<<h<<",\"v\":"<<v<<",\"hmin\":"<<hmin<<",\"hmax\":"<<hmax<<",\"vmin\":"<<vmin<<",\"vmax\":"<<vmax<<",\"min\":"<<rmin<<",\"max\":"<<rmax<<",\"hres\":"<<hres<<",\"vres\":"<<vres<<",\"mask\":"<<mask<<",\"frames\":[";
 double sum=0,square=0,deltaSum=0,deltaSquare=0;long count=0,low=0,high=0,invalid=0;
 const int frames=collectNoise?128:3;
 for(int f=0;f<frames;++f)
 {
  if(mode=="sensor_motion"){const P q(f==1?P(.5,.2,.1,.05,-.1,.2):P());sensor->SetPose(q);rays->SetLocalPose(q);}
  if(mode=="target_motion"&&!objects.empty())objects[0].visual->SetLocalPosition(f==1?V(6,0,0):V(4,0,0));
  if(mode=="retro_change"&&!objects.empty()){objects[0].retro=f==1?750.:150.;objects[0].visual->SetUserData("laser_retro",objects[0].retro);}
  if(mode=="visibility_change"&&!objects.empty())objects[0].visual->SetVisible(f!=1);
  if(!sensor->Update(std::chrono::microseconds(4000+f*50000)))throw std::runtime_error("Update failed");std::unique_lock<std::mutex> lock(mutex);
  if(!cv.wait_for(lock,std::chrono::seconds(3),[&]{return scans>f&&clouds>f&&rawFrames>f;}))throw std::runtime_error("Missing transport frame");
  if(collectNoise)for(int i=0;i<scan.ranges_size();++i)
  {
   const double x=scan.ranges(i),b=raw[i*rawChannels];if(!std::isfinite(x)||!std::isfinite(b)){++invalid;continue;}
   ++count;sum+=x;square+=x*x;const double d=x-b;deltaSum+=d;deltaSquare+=d*d;low+=x==static_cast<float>(rmin);high+=x==static_cast<float>(rmax);
  }
  if(f>=3)continue;
  if(f)out<<',';out<<"{\"time_us\":"<<scan.header().stamp().sec()*1000000LL+scan.header().stamp().nsec()/1000<<",\"cloud_time_us\":"<<cloud.header().stamp().sec()*1000000LL+cloud.header().stamp().nsec()/1000<<",\"frame_id\":"<<std::quoted(scan.frame())<<",\"scan_width\":"<<scan.count()<<",\"scan_height\":"<<scan.vertical_count()<<",\"cloud_width\":"<<cloud.width()<<",\"cloud_height\":"<<cloud.height()<<",\"point_step\":"<<cloud.point_step()<<",\"row_step\":"<<cloud.row_step()<<",\"dense\":"<<(cloud.is_dense()?"true":"false")<<",\"angle_step\":";Num(out,scan.angle_step());out<<",\"vertical_angle_step\":";Num(out,scan.vertical_angle_step());out<<",\"render_hmax\":"<<rays->AngleMax().Radian()<<",\"render_vmax\":"<<rays->VerticalAngleMax().Radian()<<",\"pose_ned\":";Pose(out,rays->WorldPose());out<<",\"raw_width\":"<<rawWidth<<",\"raw_height\":"<<rawHeight<<",\"raw_channels\":"<<rawChannels<<",\"raw\":[";
  for(size_t i=0;i<raw.size();++i){if(i)out<<',';Num(out,raw[i]);}out<<"],\"ranges\":[";for(int i=0;i<scan.ranges_size();++i){if(i)out<<',';Num(out,scan.ranges(i));}out<<"],\"intensities\":[";for(int i=0;i<scan.intensities_size();++i){if(i)out<<',';Num(out,scan.intensities(i));}
  out<<"],\"points_frd\":[";if(cloud.point_step()!=18)throw std::runtime_error("Unexpected point layout");for(unsigned i=0;i<cloud.width()*cloud.height();++i){float values[4];uint16_t ring;std::memcpy(values,cloud.data().data()+i*18,16);std::memcpy(&ring,cloud.data().data()+i*18+16,2);if(i)out<<',';out<<'[';Num(out,values[0]);out<<',';Num(out,-values[1]);out<<',';Num(out,-values[2]);out<<',';Num(out,values[3]);out<<','<<ring<<']';}
  out<<"],\"objects\":[";for(size_t i=0;i<objects.size();++i){if(i)out<<',';const auto& o=objects[i];out<<"{\"pose_ned\":";Pose(out,o.visual->WorldPose());out<<",\"size\":["<<o.size.X()<<','<<o.size.Y()<<','<<o.size.Z()<<"],\"retro\":"<<o.retro<<",\"mask\":"<<o.mask<<",\"visible\":"<<(!(mode=="visibility_change"&&f==1)?"true":"false")<<'}';}out<<"]}";
 }
 out<<"]";
 // Read the actual renderer's lookup texture, not a second implementation of
 // its projection formula. This is a development-only Ogre introspection API.
 auto* ogre=dynamic_cast<gz::rendering::Ogre2RenderEngine*>(engine);
 auto* textures=ogre->OgreRoot()->getRenderSystem()->getTextureGpuManager();
 auto* sampler=textures->findTextureNoThrow(rays->Name()+"_samplerTex");
 if(!sampler)throw std::runtime_error("Actual renderer lookup texture missing");
 Ogre::Image2 samplerImage;samplerImage.convertFromTexture(sampler,0,0);const auto pixels=samplerImage.getData(0);
 out<<",\"cube_uv\":[";for(unsigned y=0;y<sampler->getHeight();++y)for(unsigned x=0;x<sampler->getWidth();++x)
 {
  float values[4];std::memcpy(values,pixels.at(x,y,0),sizeof(values));if(x||y)out<<',';
  out<<'['<<values[0]<<','<<values[1]<<','<<values[2]<<']';
 }
 out<<"],\"face_sizes\":[";for(int face=0;face<6;++face)
 {
  if(face)out<<',';auto* target=textures->findTextureNoThrow(rays->Name()+"_first_pass_"+std::to_string(face));
  out<<(target?target->getWidth():0);
 }
 auto material=Ogre::MaterialManager::getSingleton().getByName("GpuRaysScan2nd");
 auto* samplerBlock=material->getTechnique(0)->getPass(0)->getTextureUnitState(1)->getSamplerblock();
 out<<"],\"sampler_address_u\":"<<int(samplerBlock->mU)<<",\"sampler_address_v\":"<<int(samplerBlock->mV);
 material.setNull(); // The reference must release Ogre objects before unloading the renderer.
 if(collectNoise)out<<",\"noise_stats\":{\"frames\":"<<frames<<",\"finite_samples\":"<<count<<",\"invalid_samples\":"<<invalid<<",\"mean\":"<<(count?sum/count:0)<<",\"variance\":"<<(count?square/count-(sum/count)*(sum/count):0)<<",\"delta_mean\":"<<(count?deltaSum/count:0)<<",\"delta_variance\":"<<(count?deltaSquare/count-(deltaSum/count)*(deltaSum/count):0)<<",\"at_min\":"<<low<<",\"at_max\":"<<high<<'}';out<<"}\n";out.close();
 connection.reset();node.Unsubscribe("/xovium_gpu_lidar");node.Unsubscribe("/xovium_gpu_lidar/points");rays.reset();manager.Remove(sensor->Id());engine->DestroyScene(scene);gz::rendering::unloadEngine(engine->Name());
}
