// Execute actual gz-sensors CPU lidar and gz-sim/DART-Bullet ray intersections.
#include <gz/sensors/CpuLidarSensor.hh>
#include <gz/sensors/config.hh>
#include <gz/math/Rand.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/RaycastData.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/Physics.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <sdf/sdf.hh>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <cstring>
#include <limits>
#include <cmath>
using V=gz::math::Vector3d;using P=gz::math::Pose3d;
void Num(std::ostream& o,double x){if(std::isnan(x))o<<"\"nan\"";else if(std::isinf(x))o<<(x<0?"\"-inf\"":"\"inf\"");else o<<x;}
void Vec(std::ostream& o,const V& p){o<<'[';Num(o,p.X());o<<',';Num(o,-p.Y());o<<',';Num(o,-p.Z());o<<']';}
void Pose(std::ostream& o,const P& p){o<<'['<<p.X()<<','<<-p.Y()<<','<<-p.Z()<<','<<p.Rot().X()<<','<<-p.Rot().Y()<<','<<-p.Rot().Z()<<','<<p.Rot().W()<<']';}
struct Object{P pose;V size;};
struct Case{std::string name;int h=9,v=3;double hmin=-.7,hmax=.7,vmin=-.2,vmax=.2,min=.1,max=10;P pose{};std::string noise;bool physics=false;std::vector<Object> objects;};
class RayDriver:public gz::sim::System,public gz::sim::ISystemPreUpdate,public gz::sim::ISystemPostUpdate
{
 public:std::vector<std::pair<V,V>> rays;std::vector<gz::sensors::CpuLidarSensor::RayResult> results;gz::sim::Entity entity=gz::sim::kNullEntity;
 void PreUpdate(const gz::sim::UpdateInfo&,gz::sim::EntityComponentManager& e)override
 {
  using namespace gz::sim;auto world=e.EntityByComponents(components::World());
  if(world&&!e.Component<components::PhysicsCollisionDetector>(world))e.CreateComponent(world,components::PhysicsCollisionDetector("bullet"));
  entity=e.EntityByComponents(components::Model(),components::Name("carrier"));
  if(entity&&!e.Component<components::RaycastData>(entity)){components::RaycastDataInfo data;for(const auto& r:rays)data.rays.push_back({r.first,r.second});e.CreateComponent(entity,components::RaycastData(data));}
 }
 void PostUpdate(const gz::sim::UpdateInfo&,const gz::sim::EntityComponentManager& e)override
 {if(auto* data=e.Component<gz::sim::components::RaycastData>(entity)){results.clear();for(const auto& r:data->Data().results){gz::sensors::CpuLidarSensor::RayResult x;x.point=r.point;x.normal=r.normal;x.fraction=r.fraction;results.push_back(x);}}}
};
std::vector<gz::sensors::CpuLidarSensor::RayResult> Raycast(const Case& c,const std::vector<std::pair<V,V>>& rays)
{
 std::ostringstream xml;xml<<std::setprecision(17)<<"<sdf version='1.12'><world name='rays'><gravity>0 0 0</gravity><physics name='p' type='ignored'><max_step_size>.004</max_step_size><real_time_factor>0</real_time_factor><dart><collision_detector>bullet</collision_detector></dart></physics><plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/><model name='carrier'><static>true</static><pose>"<<c.pose<<"</pose><link name='link'/></model>";
 int n=0;for(const auto& o:c.objects)xml<<"<model name='target"<<n++<<"'><static>true</static><pose>"<<o.pose<<"</pose><link name='link'><collision name='shape'><geometry><box><size>"<<o.size<<"</size></box></geometry></collision></link></model>";
 xml<<"</world></sdf>";gz::sim::ServerConfig cfg;cfg.SetSdfString(xml.str());cfg.SetUpdateRate(1000);gz::sim::Server server(cfg);auto driver=std::make_shared<RayDriver>();driver->rays=rays;if(!server.AddSystem(driver).value_or(false)||!server.Run(true,5,false))throw std::runtime_error("Physics ray server failed");if(driver->results.size()!=rays.size())throw std::runtime_error("Physics did not return complete ray results");return driver->results;
}
int main(int argc,char** argv)
{
 if(argc!=2)throw std::runtime_error("Expected output file");std::ofstream out(argv[1]);out<<std::setprecision(17);const double nan=std::numeric_limits<double>::quiet_NaN(),inf=std::numeric_limits<double>::infinity();
 std::vector<Case> cases;auto add=[&](std::string n)->Case&{cases.emplace_back();cases.back().name=n;return cases.back();};
 add("numeric");auto& one=add("single_minimum");one.h=one.v=1;one.hmin=.3;one.hmax=.8;one.vmin=-.2;one.vmax=.4;
 auto& zero=add("zero_minimum");zero.min=0;auto& wide=add("full_sphere");wide.h=17;wide.v=5;wide.hmin=-M_PI;wide.hmax=M_PI;wide.vmin=-M_PI/2;wide.vmax=M_PI/2;
 auto& pose=add("numeric_pose");pose.pose=P(.2,-.3,.4,.1,-.2,.7);
 for(const std::string name:{"world_wall","world_box","world_occlusion","world_rotated_mount","world_moved_mount","world_inside","world_minimum","world_miss","world_grid","world_far_wall"})
 {
  auto& c=add(name);c.physics=true;c.objects={{{4,0,0,0,0,0},{.2,10,10}}};
  if(name=="world_box")c.objects={{{4,0,0,0,0,0},{1,2,1}}};
  if(name=="world_occlusion")c.objects={{{4,0,0,0,0,0},{1,3,2}},{{2,0,0,0,0,0},{.5,1,.5}}};
  if(name=="world_rotated_mount")c.pose=P(1,-1,.2,.1,.2,.4);
  if(name=="world_moved_mount")c.pose=P(.5,-.2,.1,0,0,0);
  if(name=="world_inside"){c.pose=P(4,0,0,0,0,0);c.objects={{{4,0,0,0,0,0},{1,2,1}}};}
  if(name=="world_minimum"){c.min=2;c.objects.push_back({{1,0,0,0,0,0},{.2,10,10}});}
  if(name=="world_miss")c.objects={{{-3,0,0,0,0,0},{1,2,1}}};
  if(name=="world_grid"){c.h=19;c.v=7;c.hmin=-1.2;c.hmax=1.2;c.vmin=-.6;c.vmax=.6;c.objects={{{4,0,0,0,0,0},{.2,4,2}}};}
  if(name=="world_far_wall")c.objects={{{8,0,0,0,0,0},{.2,10,10}}};
 }
 for(const auto& item:std::vector<std::pair<std::string,std::string>>{{"gaussian","<mean>.03</mean><stddev>.1</stddev>"},{"bias","<stddev>.1</stddev><bias_mean>.4</bias_mean><bias_stddev>0</bias_stddev>"},{"bias_stddev_only","<bias_stddev>.2</bias_stddev>"},{"dynamic_zero_dt","<dynamic_bias_stddev>.1</dynamic_bias_stddev><dynamic_bias_correlation_time>10</dynamic_bias_correlation_time>"},{"clamped_noise","<mean>0</mean><stddev>5</stddev>"}})
 {auto& c=add(item.first);c.h=c.v=1;c.hmin=c.hmax=c.vmin=c.vmax=0;c.noise="<noise><type>gaussian</type>"+item.second+"</noise>";}
 auto& quantized=add("unsupported_quantized");quantized.h=quantized.v=1;quantized.noise="<noise><type>gaussian_quantized</type><stddev>1</stddev><precision>.1</precision></noise>";
 out<<"{\"gz_sensors_version\":\""<<GZ_SENSORS_VERSION_FULL<<"\",\"cases\":[";bool first=true;
 for(size_t ordinal=0;ordinal<cases.size();++ordinal)
 {
  const auto& c=cases[ordinal];gz::math::Rand::Seed(1234);const std::string topic="/cpu_reference/"+std::to_string(ordinal);std::ostringstream xml;xml<<std::setprecision(17)<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='lidar' type='lidar'><topic>"<<topic<<"</topic><frame_id>lidar-frame</frame_id><lidar><scan><horizontal><samples>"<<c.h<<"</samples><resolution>1</resolution><min_angle>"<<c.hmin<<"</min_angle><max_angle>"<<c.hmax<<"</max_angle></horizontal><vertical><samples>"<<c.v<<"</samples><resolution>1</resolution><min_angle>"<<c.vmin<<"</min_angle><max_angle>"<<c.vmax<<"</max_angle></vertical></scan><range><min>"<<c.min<<"</min><max>"<<c.max<<"</max><resolution>.01</resolution></range>"<<c.noise<<"</lidar></sensor></link></model></sdf>";
  sdf::SDFPtr doc(new sdf::SDF);sdf::init(doc);if(!sdf::readString(xml.str(),doc))throw std::runtime_error("Sensor SDF failed");gz::sensors::CpuLidarSensor sensor;if(!sensor.Load(doc->Root()->GetElement("model")->GetElement("link")->GetElement("sensor")))throw std::runtime_error("CPU sensor load failed");sensor.SetPose(c.pose);
  const auto rays=sensor.GenerateRays();std::vector<gz::sensors::CpuLidarSensor::RayResult> input(rays.size());
  if(c.physics)input=Raycast(c,rays);else for(size_t i=0;i<input.size();++i){const double f[]={0,.1,.5,1,-.001,1.001,nan,inf};input[i].fraction=c.noise.empty()?f[i%8]:.5;input[i].intensity=.25*i;}
  sensor.SetRaycastResults(input);std::vector<double> ranges;sensor.Ranges(ranges);
  gz::transport::Node node;std::mutex mutex;std::condition_variable cv;gz::msgs::LaserScan scan;gz::msgs::PointCloudPacked cloud;bool gotScan=false,gotCloud=false;
  std::function<void(const gz::msgs::LaserScan&)> scanCb=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);scan=m;gotScan=true;cv.notify_all();};std::function<void(const gz::msgs::PointCloudPacked&)> cloudCb=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);cloud=m;gotCloud=true;cv.notify_all();};node.Subscribe(topic,scanCb);node.Subscribe(topic+"/points",cloudCb);
  for(int i=0;i<1000&&!sensor.HasConnections();++i)std::this_thread::sleep_for(std::chrono::milliseconds(2));std::this_thread::sleep_for(std::chrono::milliseconds(50));
  if(!sensor.Update(std::chrono::microseconds(4000)))throw std::runtime_error("CPU sensor update failed");std::unique_lock<std::mutex> lock(mutex);if(!cv.wait_for(lock,std::chrono::seconds(3),[&]{return gotScan&&gotCloud;}))throw std::runtime_error("Missing transport output");
  if(!first)out<<',';first=false;out<<"{\"name\":"<<std::quoted(c.name)<<",\"physics\":"<<(c.physics?"true":"false")<<",\"sdf\":"<<std::quoted(xml.str())<<",\"h\":"<<c.h<<",\"v\":"<<c.v<<",\"hmin\":"<<c.hmin<<",\"hmax\":"<<c.hmax<<",\"vmin\":"<<c.vmin<<",\"vmax\":"<<c.vmax<<",\"min\":"<<c.min<<",\"max\":"<<c.max<<",\"sensor_pose_ned\":";Pose(out,c.pose);
  out<<",\"rays_frd\":[";for(size_t i=0;i<rays.size();++i){if(i)out<<',';out<<'[';Vec(out,rays[i].first);out<<',';Vec(out,rays[i].second);out<<']';}
  out<<"],\"input\":[";for(size_t i=0;i<input.size();++i){if(i)out<<',';out<<'[';Num(out,input[i].fraction);out<<',';Num(out,input[i].intensity);out<<']';}
  out<<"],\"ranges\":[";for(int i=0;i<scan.ranges_size();++i){if(i)out<<',';Num(out,scan.ranges(i));}
  out<<"],\"intensities\":[";for(int i=0;i<scan.intensities_size();++i){if(i)out<<',';Num(out,scan.intensities(i));}
  out<<"],\"time_us\":"<<scan.header().stamp().sec()*1000000LL+scan.header().stamp().nsec()/1000<<",\"frame_id\":"<<std::quoted(scan.frame())<<",\"angle_step\":"<<scan.angle_step()<<",\"vertical_angle_step\":"<<scan.vertical_angle_step()<<",\"point_step\":"<<cloud.point_step()<<",\"row_step\":"<<cloud.row_step()<<",\"dense\":"<<(cloud.is_dense()?"true":"false")<<",\"points_frd\":[";
  if(cloud.point_step()!=18)throw std::runtime_error("Unexpected actual cloud layout");for(size_t i=0;i<input.size();++i){float values[4];uint16_t ring;std::memcpy(values,cloud.data().data()+i*18,16);std::memcpy(&ring,cloud.data().data()+i*18+16,2);if(i)out<<',';out<<'[';Num(out,values[0]);out<<',';Num(out,-values[1]);out<<',';Num(out,-values[2]);out<<',';Num(out,values[3]);out<<','<<ring<<']';}
  out<<"],\"objects\":[";for(size_t i=0;i<c.objects.size();++i){if(i)out<<',';out<<"{\"pose_ned\":";Pose(out,c.objects[i].pose);out<<",\"size\":["<<c.objects[i].size.X()<<','<<c.objects[i].size.Y()<<','<<c.objects[i].size.Z()<<"]}";}out<<']';lock.unlock();node.Unsubscribe(topic);node.Unsubscribe(topic+"/points");
  if(!c.noise.empty())
  {
   out<<",\"noise_samples\":[";for(int n=0;n<10000;++n){sensor.SetRaycastResults(input);sensor.Ranges(ranges);if(n)out<<',';Num(out,ranges[0]);}out<<']';
  }
  out<<'}';
 }
 out<<"]}\n";
}
