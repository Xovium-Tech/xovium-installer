// Actual pinned gz-math grids and loaded gz-sim EnvironmentalSensorSystem.
#include "TransformTypes.hh"
#include <gz/sim/SystemLoader.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/CustomSensor.hh>
#include <gz/sim/components/Environment.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/SphericalCoordinates.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <sdf/Plugin.hh>
#include <sdf/Sensor.hh>
#include <sdf/sdf.hh>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <vector>
#include <stdexcept>
#include <algorithm>
#include <random>
#include <map>
namespace sim=gz::sim;namespace c=sim::components;
using V=gz::math::Vector3d;using P=gz::math::Pose3d;using Grid=gz::math::InMemoryTimeVaryingVolumetricGrid<double>;using Factory=gz::math::InMemoryTimeVaryingVolumetricGridFactory<double,double>;
struct Point{double time;V position;double value;};
void Vec(std::ostream& o,const V& v){o<<'['<<v.X()<<','<<v.Y()<<','<<v.Z()<<']';}
void Number(std::ostream& o,std::optional<double> v){if(v&&std::isfinite(*v))o<<*v;else if(v)o<<std::quoted(std::isnan(*v)?"nan":(*v>0?"+inf":"-inf"));else o<<"null";}
Grid Build(const std::vector<Point>& points){Factory f;for(const auto& p:points)f.AddPoint(p.time,p.position,p.value);return f.Build();}
std::vector<Point> Data(int mode)
{
 std::vector<Point> result;
 const std::vector<double> times=mode==5?std::vector<double>{5,9}:mode==6?std::vector<double>{0}:mode==11?std::vector<double>{-3,0,2}:std::vector<double>{0,2,5};
 for(double t:times)for(double x:{-2.,0.,3.})for(double y:{-1.,2.})for(double z:{0.,4.})
 {
  if(mode==1&&x==0&&y==2&&z==4)continue;
  if(mode==2&&(y!=2||z!=0))continue;
  if(mode==3&&z!=0)continue;
  if(mode==4&&(x!=0||y!=2||z!=0))continue;
  V p(x,y,z);if(mode==7)p.X()+=t;if(mode==10)p*=1.e-4;
  result.push_back({t,p,mode==9||mode==10?x*x*y+3*y*z*z-2*t*x*z+4*t*t:20+2*x-3*y+4*z+7*t});
 }
 if(mode==8)result.push_back({0,V(0,2,0),999});
 if(mode==12){std::reverse(result.begin(),result.end());result.push_back({0,V(0,2,0),999});}
 if(mode==13){for(auto& p:result)if(p.time==0)p.time=-0.;result.push_back({0.,V(-0.,2.,-0.),999});}
 return result;
}
void Numeric(std::ostream& out)
{
 out<<"\"grids\":[";
 const char* names[]={"nonuniform","sparse","line","plane","point","nonzero_first_time","single_time","moving_extent","duplicate_last_wins","nonlinear_values","tiny_grid","negative_times","unordered_input","signed_zero_time"};
 for(int mode=0;mode<14;++mode)
 {
  const auto points=Data(mode);const auto grid=Build(points);if(mode)out<<',';out<<"{\"name\":"<<std::quoted(names[mode])<<",\"points\":[";bool comma=false;
  for(const auto& p:points){if(comma)out<<',';comma=true;out<<'['<<p.time<<','<<p.position.X()<<','<<p.position.Y()<<','<<p.position.Z()<<','<<p.value<<']';}
  out<<"],\"queries\":[";comma=false;
  std::vector<V> queries{V(0,0,1),V(-2,-1,0),V(3,2,4),V(.5,.5,1.5),V(0,2,0),V(.5,2,0),V(.5,.5,0),V(-2-.5e-6,-1,0),V(3+.5e-6,2,4),V(3-.5e-6,2,4),V(0,2,4),V(100,0,0),V(5,0,1)};
  std::mt19937 rng(7281);std::uniform_real_distribution<double> unit(0,1);
  for(int i=0;i<32;++i){double x=-2+5*unit(rng),y=-1+3*unit(rng),z=4*unit(rng);queries.emplace_back(x,y,z);}
  if(mode==10)for(auto& q:queries)q*=1.e-4;
  for(double time:{0.,.004,1.,2.,4.999999,5.,5.000001,6.,9.,10.})for(bool fixed:{false,true})for(const auto& q:queries)
  {
   auto session=std::optional{grid.CreateSession()};if(!fixed)session=grid.StepTo(*session,time);std::optional<double> value;if(session)value=grid.LookUp(*session,q);
   if(comma)out<<',';comma=true;out<<"{\"time\":"<<time<<",\"static\":"<<(fixed?"true":"false")<<",\"position\":";Vec(out,q);out<<",\"session\":"<<(session?"true":"false")<<",\"value\":";Number(out,value);out<<'}';
  }
  out<<"],\"sequential\":[";auto session=std::optional{grid.CreateSession()};comma=false;
  for(double time:{0.,.004,1.,2.,4.999999,5.,5.,5.000001,6.})
  {if(session)session=grid.StepTo(*session,time);if(comma)out<<',';comma=true;out<<"{\"time\":"<<time<<",\"session\":"<<(session?"true":"false")<<",\"value\":";Number(out,session?grid.LookUp(*session,V(0,2,0)):std::nullopt);out<<'}';}
  out<<"]}";
 }
 out<<"],\"transforms\":[";bool comma=false;
 for(auto type:{sim::GLOBAL,sim::LOCAL,sim::ADD_VELOCITY_GLOBAL,sim::ADD_VELOCITY_LOCAL})for(double yaw:{0.,.5,1.5707963267948966})for(double roll:{0.,.3})
 {
  const P pose(3,-2,5,roll,-.2,yaw);const V velocity(4,-3,2),reading(8,5,-1);const auto result=sim::transformFrame(type,pose,velocity,reading);if(comma)out<<',';comma=true;
  out<<"{\"type\":"<<int(type)<<",\"quaternion_xyzw\":["<<pose.Rot().X()<<','<<pose.Rot().Y()<<','<<pose.Rot().Z()<<','<<pose.Rot().W()<<"],\"velocity\":";Vec(out,velocity);out<<",\"reading\":";Vec(out,reading);out<<",\"result\":";Vec(out,result);out<<'}';
 }
 out<<']';
}
void Coordinates(std::ostream& out)
{
 out<<",\"coordinates\":[";bool comma=false;
 const V origins[]={V(47.397742,8.545594,489.4),V(0,0,0),V(-33,151,100),V(89.9,179.9,-20)};
 const V positions[]={V::Zero,V(1,2,3),V(10000,-20000,500),V(-5,-6,-7)};
 for(bool present:{false,true})for(const auto& origin:origins)for(double heading:{0.,.7,-1.2})for(const auto& p:positions)for(int reference=0;reference<5;++reference)
 {
  sim::EntityComponentManager ecm;auto world=ecm.CreateEntity();ecm.CreateComponent(world,c::World());
  if(present)ecm.CreateComponent(world,c::SphericalCoordinates(gz::math::SphericalCoordinates(gz::math::SphericalCoordinates::EARTH_WGS84,gz::math::Angle(origin.X()*M_PI/180),gz::math::Angle(origin.Y()*M_PI/180),origin.Z(),gz::math::Angle(heading))));
  const auto refs=std::vector<gz::math::SphericalCoordinates::CoordinateType>{gz::math::SphericalCoordinates::LOCAL,gz::math::SphericalCoordinates::GLOBAL,gz::math::SphericalCoordinates::ECEF,gz::math::SphericalCoordinates::SPHERICAL,gz::math::SphericalCoordinates::SPHERICAL};
  auto fields=c::EnvironmentalData::MakeShared({},refs[reference],reference==4?c::EnvironmentalData::ReferenceUnits::DEGREES:c::EnvironmentalData::ReferenceUnits::RADIANS,false);
  const auto value=sim::getGridFieldCoordinates(ecm,p,fields);if(comma)out<<',';comma=true;
  out<<"{\"origin_present\":"<<(present?"true":"false")<<",\"origin_deg_m\":";Vec(out,origin);out<<",\"heading_rad\":"<<heading<<",\"reference\":"<<reference<<",\"world_position\":";Vec(out,p);out<<",\"result\":";if(value)Vec(out,*value);else out<<"null";out<<'}';
 }
 out<<']';
}
void System(std::ostream& out,const std::string& name,const std::string& options,bool fixed,bool missing,bool vector)
{
 sim::EntityComponentManager ecm;sim::EventManager events;sim::SystemLoader loader;
 auto world=ecm.CreateEntity();ecm.CreateComponent(world,c::World());ecm.CreateComponent(world,c::Name("environment_reference"));
 auto parent=ecm.CreateEntity();ecm.CreateComponent(parent,c::Model());ecm.CreateComponent(parent,c::Name("vehicle"));ecm.CreateComponent(parent,c::ParentEntity(world));ecm.CreateComponent(parent,c::Pose(P::Zero));ecm.SetParentEntity(parent,world);
 auto entity=ecm.CreateEntity();ecm.CreateComponent(entity,c::Name("probe"));ecm.CreateComponent(entity,c::ParentEntity(parent));ecm.CreateComponent(entity,c::Pose(P::Zero));ecm.SetParentEntity(entity,parent);
 const auto topic="/xovium_environment/"+name;const auto xml="<sdf version='1.12' xmlns:gz='https://gazebosim.org'><model name='m'><link name='l'><sensor name='probe' type='custom' gz:type='environmental_sensor/temperature'><always_on>true</always_on><update_rate>1</update_rate><topic>"+topic+"</topic>"+options+"</sensor></link></model></sdf>";
 sdf::SDFPtr doc(new sdf::SDF);sdf::init(doc);if(!sdf::readString(xml,doc))throw std::runtime_error("parse failed");sdf::Sensor definition;auto errs=definition.Load(doc->Root()->GetElement("model")->GetElement("link")->GetElement("sensor"));if(!errs.empty())throw std::runtime_error("sensor load failed");ecm.CreateComponent(entity,c::CustomSensor(definition));
 c::EnvironmentalData::FrameT fields;std::map<std::string,std::vector<Point>> inputs;for(const std::string field:{"temperature","x","y","z"}){auto pts=Data(0);for(auto& p:pts)if(field!="temperature")p.value=field=="x"?8+p.time:field=="y"?5+2*p.time:-1+3*p.time;fields[field]=Build(pts);inputs[field]=pts;}
 if(!missing)ecm.CreateComponent(world,c::Environment(c::EnvironmentalData::MakeShared(fields,gz::math::SphericalCoordinates::LOCAL,c::EnvironmentalData::ReferenceUnits::RADIANS,fixed)));
 auto system=loader.LoadPlugin(sdf::Plugin("gz-sim-environmental-sensor-system","gz::sim::systems::EnvironmentalSystem",""));if(!system)throw std::runtime_error("load plugin failed");auto* conf=(*system)->QueryInterface<sim::ISystemConfigure>();auto* pre=(*system)->QueryInterface<sim::ISystemPreUpdate>();auto* post=(*system)->QueryInterface<sim::ISystemPostUpdate>();conf->Configure(world,nullptr,ecm,events);
 struct Message{int64_t stamp;std::string frame;V value;};std::vector<Message> inbox;std::mutex mutex;std::condition_variable cv;gz::transport::Node node;
 auto append=[&](const auto& msg,V value){std::lock_guard<std::mutex> lock(mutex);inbox.push_back({msg.header().stamp().sec()*1000000LL+msg.header().stamp().nsec()/1000,msg.header().data_size()?msg.header().data(0).value(0):"",value});cv.notify_all();};
 std::function<void(const gz::msgs::Double&)> scalar=[&](const auto& m){append(m,V(m.data(),0,0));};std::function<void(const gz::msgs::Vector3d&)> vec=[&](const auto& m){append(m,V(m.x(),m.y(),m.z()));};if(vector)node.Subscribe(topic,vec);else node.Subscribe(topic,scalar);
 sim::UpdateInfo init;init.simTime=std::chrono::microseconds(0);pre->PreUpdate(init,ecm);ecm.ClearNewlyCreatedEntities();std::this_thread::sleep_for(std::chrono::milliseconds(250));
 const int64_t times[]={4000,8000,500000,1000000,1000000,1500000,2000000,4999999,5000000,5000001,6000000};
 out<<"{\"name\":"<<std::quoted(name)<<",\"options_xml\":"<<std::quoted(options)<<",\"static\":"<<(fixed?"true":"false")<<",\"missing_environment\":"<<(missing?"true":"false")<<",\"vector\":"<<(vector?"true":"false")<<",\"configured_rate_hz\":1,\"fields\":[";
 bool fieldComma=false;for(const auto& [field,points]:inputs){if(fieldComma)out<<',';fieldComma=true;out<<"{\"name\":"<<std::quoted(field)<<",\"points\":[";bool pointComma=false;for(const auto& p:points){if(pointComma)out<<',';pointComma=true;out<<'['<<p.time<<','<<p.position.X()<<','<<p.position.Y()<<','<<p.position.Z()<<','<<p.value<<']';}out<<"]}";}out<<"],\"frames\":[";
 for(int i=0;i<11;++i)
 {
  const P pose(i==5?100:.5,.5,1.5,.2,-.1,.5);const V velocity(4,-3,2);ecm.SetComponentData<c::Pose>(entity,pose);ecm.SetComponentData<c::WorldLinearVelocity>(entity,velocity);
  sim::UpdateInfo info;info.simTime=std::chrono::microseconds(times[i]);info.dt=std::chrono::microseconds(4000);info.paused=i==4;
  {std::lock_guard<std::mutex> lock(mutex);inbox.clear();}pre->PreUpdate(info,ecm);post->PostUpdate(info,ecm);ecm.ClearNewlyCreatedEntities();
  {std::unique_lock<std::mutex> lock(mutex);cv.wait_for(lock,std::chrono::milliseconds(100),[&]{return !inbox.empty();});if(i)out<<',';out<<"{\"time_us\":"<<times[i]<<",\"paused\":"<<(info.paused?"true":"false")<<",\"position\":";Vec(out,pose.Pos());out<<",\"quaternion_xyzw\":["<<pose.Rot().X()<<','<<pose.Rot().Y()<<','<<pose.Rot().Z()<<','<<pose.Rot().W()<<"],\"velocity\":";Vec(out,velocity);out<<",\"messages\":[";bool comma=false;for(const auto& m:inbox){if(comma)out<<',';comma=true;out<<"{\"time_us\":"<<m.stamp<<",\"frame_id\":"<<std::quoted(m.frame)<<",\"value\":";Vec(out,m.value);out<<'}';}out<<"]}";}
 }
 node.Unsubscribe(topic);out<<"]}";
}
int main(int argc,char** argv)
{
 if(argc!=2)throw std::runtime_error("output path required");std::ofstream out(argv[1]);out<<std::setprecision(17)<<"{\"gz_sim_version\":\"10.5.0\",\"gz_math_version\":\"9.3.0\",";Numeric(out);Coordinates(out);out<<",\"systems\":[";
 System(out,"scalar","<frame_id>temperature-frame</frame_id>",false,false,false);out<<',';
 System(out,"static_scalar","",true,false,false);out<<',';
 System(out,"missing_environment","",false,true,false);out<<',';
 System(out,"missing_field","<environment_variable>unknown</environment_variable>",false,false,false);out<<',';
 for(int i=0;i<4;++i)
 {if(i)out<<',';const std::string names[]={"GLOBAL","LOCAL","ADD_VELOCITY_GLOBAL","ADD_VELOCITY_LOCAL"};System(out,"vector_"+names[i],"<output_format>vector3</output_format><transform_type>"+names[i]+"</transform_type><environment_variable_x>x</environment_variable_x><environment_variable_y>y</environment_variable_y><environment_variable_z>z</environment_variable_z>",false,false,true);}
 out<<',';System(out,"omitted_axes","<output_format>vector3</output_format><environment_variable_x>x</environment_variable_x>",false,false,true);out<<"]}\n";
}
