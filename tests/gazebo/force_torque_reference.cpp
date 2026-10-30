// Execute the pinned ForceTorqueSensor and the actual Gazebo/DART joint system.
#include <gz/sensors/ForceTorqueSensor.hh>
#include <gz/sensors/config.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/Utility.hh>
#include <gz/msgs/wrench.pb.h>
#include <gz/math/Rand.hh>
#include <sdf/Sensor.hh>
#include <sdf/ForceTorque.hh>
#include <sdf/Noise.hh>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <array>
#include <vector>
using V=gz::math::Vector3d;using Q=gz::math::Quaterniond;
void Vec(const V& v){std::cout<<'['<<v.X()<<','<<v.Y()<<','<<v.Z()<<']';}
void Wrench(const gz::msgs::Wrench& m){std::cout<<"{\"force\":";Vec(gz::msgs::Convert(m.force()));std::cout<<",\"torque\":";Vec(gz::msgs::Convert(m.torque()));std::cout<<",\"time_ns\":"<<m.header().stamp().sec()*1000000000LL+m.header().stamp().nsec()<<'}';}
struct Inbox
{
 gz::transport::Node node;std::mutex mutex;std::condition_variable ready;gz::msgs::Wrench value;int count=0;std::string topic;
 explicit Inbox(const std::string& name):topic(name){std::function<void(const gz::msgs::Wrench&)> cb=[this](const auto& m){std::lock_guard<std::mutex> lock(mutex);value=m;++count;ready.notify_all();};if(!node.Subscribe(topic,cb))throw std::runtime_error("subscribe failed");}
 ~Inbox(){node.Unsubscribe(topic);}
 gz::msgs::Wrench Sample(gz::sensors::ForceTorqueSensor& sensor,int64_t timeUs)
 {
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);while(!sensor.HasConnections()&&std::chrono::steady_clock::now()<deadline)std::this_thread::sleep_for(std::chrono::milliseconds(1));
  if(!sensor.HasConnections())throw std::runtime_error("connection timeout");int previous;{std::lock_guard<std::mutex> lock(mutex);previous=count;}
  if(!sensor.Update(std::chrono::microseconds(timeUs)))throw std::runtime_error("update failed");std::unique_lock<std::mutex> lock(mutex);if(!ready.wait_for(lock,std::chrono::seconds(5),[&]{return count>previous;}))throw std::runtime_error("message timeout");return value;
 }
};
sdf::Noise Noise(double mean,double stddev=0,double precision=0,double drift=0){sdf::Noise n;n.SetType(sdf::NoiseType::GAUSSIAN);n.SetMean(mean);n.SetStdDev(stddev);n.SetPrecision(precision);n.SetDynamicBiasStdDev(drift);n.SetDynamicBiasCorrelationTime(.2);return n;}
void ConfigureNoise(sdf::ForceTorque& s,int mode)
{
 if(!mode)return;const double std=mode==3?.02:0,precision=mode==2?.25:0,drift=mode==3?.5:0;
 s.SetForceXNoise(Noise(.1,std,precision,drift));s.SetForceYNoise(Noise(.2,std,precision,drift));s.SetForceZNoise(Noise(.3,std,precision,drift));
 s.SetTorqueXNoise(Noise(.01,std/10,precision,drift/10));s.SetTorqueYNoise(Noise(.02,std/10,precision,drift/10));s.SetTorqueZNoise(Noise(.03,std/10,precision,drift/10));
}
int main(int argc,char** argv)
{
 gz::math::Rand::Seed(21957);std::cout<<std::setprecision(17);
 const bool physics=argc>1&&std::string(argv[1])=="physics";
 if(physics)
 {
  const double dt=argc>2?std::stod(argv[2]):.004,offset=argc>3?std::stod(argv[3]):0;const V mount=argc>4?V(.3,-.2,.1):V::Zero;const V rotation=argc>4?V(.2,-.3,.4):V::Zero;
  std::ostringstream sdf;sdf<<"<sdf version='1.12'><world name='w'><gravity>0 0 -9.80665</gravity><physics name='p' type='ignored'><max_step_size>"<<dt<<"</max_step_size><real_time_factor>0</real_time_factor></physics><plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/><plugin filename='gz-sim-forcetorque-system' name='gz::sim::systems::ForceTorque'/><model name='rig'><link name='anchor'><gravity>false</gravity></link><link name='load'><inertial><pose>"<<offset<<" 0 0 0 0 0</pose><mass>2</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial></link><joint name='world_anchor' type='fixed'><parent>world</parent><child>anchor</child></joint><joint name='load_cell' type='fixed'><parent>anchor</parent><child>load</child><sensor name='ft' type='force_torque'><topic>/xovium_reference/joint</topic><pose>"<<mount.X()<<' '<<mount.Y()<<' '<<mount.Z()<<' '<<rotation.X()<<' '<<rotation.Y()<<' '<<rotation.Z()<<"</pose><update_rate>0</update_rate><force_torque><frame>sensor</frame><measure_direction>parent_to_child</measure_direction></force_torque></sensor></joint></model></world></sdf>";
  Inbox inbox("/xovium_reference/joint");gz::sim::ServerConfig config;config.SetSdfString(sdf.str());config.SetUpdateRate(1000);gz::sim::Server server(config);
  if(!server.Run(true,500,false))throw std::runtime_error("physics server failed");std::unique_lock<std::mutex> lock(inbox.mutex);if(!inbox.ready.wait_for(lock,std::chrono::seconds(5),[&]{return inbox.count>10;}))throw std::runtime_error("physics wrench missing");
  std::cout<<"{\"dt\":"<<dt<<",\"com_offset\":"<<offset<<",\"mount\":";Vec(mount);std::cout<<",\"mount_rpy\":";Vec(rotation);std::cout<<",\"count\":"<<inbox.count<<",\"measurement\":";Wrench(inbox.value);std::cout<<"}\n";return 0;
 }
 std::cout<<"{\"gz_sensors_version\":\""<<GZ_SENSORS_VERSION_FULL<<"\",\"cases\":[";bool first=true;int index=0;
 for(int frame=0;frame<3;++frame)for(int direction=0;direction<2;++direction)for(int pose=0;pose<3;++pose)
 {
  const auto topic="/xovium_reference/wrench/"+std::to_string(index++);sdf::Sensor c;c.SetType(sdf::SensorType::FORCE_TORQUE);c.SetName("ft");c.SetTopic(topic);sdf::ForceTorque spec;
  const sdf::ForceTorqueFrame frames[]={sdf::ForceTorqueFrame::SENSOR,sdf::ForceTorqueFrame::PARENT,sdf::ForceTorqueFrame::CHILD};spec.SetFrame(frames[frame]);spec.SetMeasureDirection(direction?sdf::ForceTorqueMeasureDirection::CHILD_TO_PARENT:sdf::ForceTorqueMeasureDirection::PARENT_TO_CHILD);
  const int noiseMode=pose;c.SetForceTorqueSensor(spec);ConfigureNoise(spec,noiseMode);c.SetForceTorqueSensor(spec);gz::sensors::ForceTorqueSensor sensor;if(!sensor.Load(c)||!sensor.Init())throw std::runtime_error("load failed");
  const V force(10,20,-30),torque(1,-2,3),jointRpy(.3,.2,-.1),parentRpy(.1,.2,-.4),childRpy(-.3,.1,.2),mount=pose?V(.4,-.2,.1):V::Zero,mountRpy=pose?V(.2,-.3,.4):V::Zero;
  const Q joint(jointRpy),sensorQ=joint*Q(mountRpy),parent(parentRpy),child(childRpy);sensor.SetForce(sensorQ.Inverse().RotateVector(force));sensor.SetTorque(sensorQ.Inverse().RotateVector(torque-joint.RotateVector(mount).Cross(force)));sensor.SetRotationParentInSensor(sensorQ.Inverse()*parent);sensor.SetRotationChildInSensor(sensorQ.Inverse()*child);
  Inbox inbox(topic);const auto m=inbox.Sample(sensor,100000);if(!first)std::cout<<',';first=false;
  std::cout<<"{\"frame\":"<<frame<<",\"direction\":"<<direction<<",\"noise_mode\":"<<noiseMode;
  for(const auto& p:std::vector<std::pair<const char*,V>>{{"force",force},{"torque",torque},{"joint_rpy",jointRpy},{"parent_rpy",parentRpy},{"child_rpy",childRpy},{"mount",mount},{"mount_rpy",mountRpy}}){std::cout<<",\""<<p.first<<"\":";Vec(p.second);}
  std::cout<<",\"measurement\":";Wrench(m);std::cout<<'}';
 }
 std::cout<<"],\"noise\":{";sdf::Sensor c;c.SetType(sdf::SensorType::FORCE_TORQUE);c.SetName("noise");c.SetTopic("/xovium_reference/wrench/noise");sdf::ForceTorque spec;spec.SetFrame(sdf::ForceTorqueFrame::SENSOR);ConfigureNoise(spec,3);c.SetForceTorqueSensor(spec);gz::sensors::ForceTorqueSensor sensor;if(!sensor.Load(c)||!sensor.Init())throw std::runtime_error("noise load failed");Inbox inbox(c.Topic());
 constexpr int count=12000;std::array<double,6> sum{},square{},lag{},previous{},initial{};
 for(int i=0;i<count;++i){const auto m=inbox.Sample(sensor,100000+10000LL*i);const V f=gz::msgs::Convert(m.force()),t=gz::msgs::Convert(m.torque());for(int axis=0;axis<6;++axis){double v=axis<3?f[axis]:t[axis-3];sum[axis]+=v;square[axis]+=v*v;if(i)lag[axis]+=v*previous[axis];else initial[axis]=v;previous[axis]=v;}}
 std::cout<<"\"samples\":"<<count<<",\"dt\":0.01,\"channels\":[";
 for(int axis=0;axis<6;++axis){if(axis)std::cout<<',';const double mean=sum[axis]/count,var=square[axis]/count-mean*mean;const double corr=(lag[axis]/(count-1)-(sum[axis]-previous[axis])*(sum[axis]-initial[axis])/((count-1.)*(count-1.)))/var;std::cout<<"{\"mean\":"<<mean<<",\"variance\":"<<var<<",\"lag1\":"<<corr<<'}';}std::cout<<"]}}\n";
}
