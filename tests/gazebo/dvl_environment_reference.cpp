// Actual gz-sensors 10.1.1 DVL environmental-table behavior, including upstream failure cases.
// Reference executable only; no expected-value estimator is implemented here.
#include <gz/sensors/DopplerVelocityLog.hh>
#include <gz/sensors/Manager.hh>
#include <gz/sensors/config.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Material.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/dvl_velocity_tracking.pb.h>
#include <gz/msgs/Utility.hh>
#include <gz/math/Rand.hh>
#include <sdf/sdf.hh>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <array>
using V=gz::math::Vector3d;using Q=gz::math::Quaterniond;
struct Case
{
  std::string name="stationary",bottom="always",water="never";
  double depth=80,bottomMean=0,bottomStd=0,waterMean=0,waterStd=0;
  V velocity{},targetVelocity{},targetAngular{},rpy{},reference{},current{1,.5,.2},gradient{},timeSlope{};
  int patches=4;bool environment=true;
};
void Vec(std::ostream& o,const V& v){o<<'['<<v.X()<<','<<v.Y()<<','<<v.Z()<<']';}
void Cov(std::ostream& o,const google::protobuf::RepeatedField<double>& c){o<<'[';for(int i=0;i<c.size();++i){if(i)o<<',';o<<c[i];}o<<']';}
void Message(std::ostream& o,const gz::msgs::DVLVelocityTracking& m)
{
  o<<"{\"stamp_sec\":"<<m.header().stamp().sec()<<",\"stamp_nsec\":"<<m.header().stamp().nsec()
   <<",\"has_velocity\":"<<(m.has_velocity()?"true":"false")<<",\"has_target\":"<<(m.has_target()?"true":"false")<<",\"target_type\":"<<m.target().type()<<",\"range\":"<<m.target().range().mean()<<",\"range_variance\":"<<m.target().range().variance()<<",\"velocity\":";Vec(o,gz::msgs::Convert(m.velocity().mean()));o<<",\"covariance\":";Cov(o,m.velocity().covariance());o<<",\"beams\":[";
  for(int i=0;i<m.beams_size();++i){if(i)o<<',';const auto& b=m.beams(i);o<<"{\"id\":"<<b.id()<<",\"locked\":"<<(b.locked()?"true":"false")<<",\"range\":"<<b.range().mean()<<",\"range_variance\":"<<b.range().variance()<<",\"velocity\":";Vec(o,gz::msgs::Convert(b.velocity().mean()));o<<",\"covariance\":";Cov(o,b.velocity().covariance());o<<'}';}o<<"]}";
}
sdf::ElementPtr Config(const Case& c,const std::string& name,const std::array<std::string,3>& variables)
{
  std::ostringstream s;s<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='"<<name<<"' type='custom' gz:type='dvl'><topic>/xovium_reference/"<<name<<"</topic><gz:dvl><type>piston</type><arrangement degrees='true'>";
  for(int i=0;i<4;++i)s<<"<beam id='"<<i+1<<"'><aperture>2</aperture><rotation>"<<45+90*i<<"</rotation><tilt>30</tilt></beam>";
  s<<"</arrangement><tracking><bottom_mode><when>"<<c.bottom<<"</when><noise type='gaussian'><mean>"<<c.bottomMean<<"</mean><stddev>"<<c.bottomStd<<"</stddev></noise></bottom_mode><water_mass_mode><when>"<<c.water<<"</when><noise type='gaussian'><mean>"<<c.waterMean<<"</mean><stddev>"<<c.waterStd<<"</stddev></noise><water_velocity>";
  for(int axis=0;axis<3;++axis)if(!variables[axis].empty())s<<'<'<<"xyz"[axis]<<'>'<<variables[axis]<<"</"<<"xyz"[axis]<<'>';
  s<<"</water_velocity><boundaries><near>20</near><far>60</far></boundaries><bins>5</bins></water_mass_mode></tracking><resolution>0.01</resolution><minimum_range>0.1</minimum_range><maximum_range>100</maximum_range><reference_frame>0 0 0 "<<c.reference.X()<<' '<<c.reference.Y()<<' '<<c.reference.Z()<<"</reference_frame></gz:dvl></sensor></link></model></sdf>";
  sdf::SDFPtr dom(new sdf::SDF);sdf::init(dom);if(!sdf::readString(s.str(),dom))throw std::runtime_error("DVL SDF parse failed");return dom->Root()->GetElement("model")->GetElement("link")->GetElement("sensor");
}
struct EnvironmentCase
{
  std::string name="global_dynamic";
  std::array<std::string,3> variables{"u","v","w"};
  std::vector<double> times{0,.5,1,1.5};
  gz::math::SphericalCoordinates::CoordinateType reference=gz::math::SphericalCoordinates::GLOBAL;
  bool staticTime=false,degreesMetadata=false,degreePoints=false,sparse=false,outside=false;
  bool differentTimes=false,singleSlice=false,beforeData=false,bothModes=false,exhaustedY=false;
  int replacement=0; // 1 valid, 2 missing variable, 3 case-mismatched variable.
  V position{2,-3,-2},rpy{},velocity{1,2,.5};
};
EnvironmentCase Scenario(int selected)
{
  EnvironmentCase c;
  switch(selected)
  {
    case 0:break;
    case 1:c.name="static_metadata_ignored";c.staticTime=true;break;
    case 2:c.name="x_only";c.variables={"u","",""};break;
    case 3:c.name="y_only";c.variables={"","v",""};break;
    case 4:c.name="z_only_optional_failure";c.variables={"","","w"};break;
    case 5:c.name="xz_optional_failure";c.variables={"u","","w"};break;
    case 6:c.name="independent_timelines";c.differentTimes=true;break;
    case 7:c.name="exhausted_y_active_z_failure";c.exhaustedY=true;break;
    case 8:c.name="spatial_support_missing";c.outside=true;break;
    case 9:c.name="sparse_nonuniform_grid";c.sparse=true;break;
    case 10:c.name="local_heading";c.reference=gz::math::SphericalCoordinates::LOCAL;break;
    case 11:c.name="geodetic_radians";c.reference=gz::math::SphericalCoordinates::SPHERICAL;break;
    case 12:c.name="degree_metadata_ignored";c.reference=gz::math::SphericalCoordinates::SPHERICAL;c.degreesMetadata=true;break;
    case 13:c.name="actual_degree_grid_unavailable";c.reference=gz::math::SphericalCoordinates::SPHERICAL;c.degreesMetadata=true;c.degreePoints=true;break;
    case 14:c.name="ecef_grid";c.reference=gz::math::SphericalCoordinates::ECEF;break;
    case 15:c.name="rotated_translated_sensor";c.rpy={.2,-.1,.7};c.position={4,-6,-4};break;
    case 16:c.name="valid_dataset_replacement";c.replacement=1;break;
    case 17:c.name="invalid_replacement_retains_old";c.replacement=2;break;
    case 18:c.name="variable_case_sensitive";c.replacement=3;break;
    case 19:c.name="single_slice_exhausted";c.singleSlice=true;break;
    case 20:c.name="before_initial_time";c.beforeData=true;c.times={0,10,15,20};break;
    case 21:c.name="repeated_interior_time";c.times={0,.5,.5,1};break;
    case 22:c.name="rewind_exhausts_cursor";c.times={0,1,.5,1.5};break;
    case 23:c.name="all_axes_empty";c.variables={"","",""};break;
    case 24:c.name="both_modes_moving_target";c.bothModes=true;c.rpy={.1,-.1,.2};break;
    case 25:c.name="terminal_foreign_cursor_failure";c.times={0,1,2};break;
    case 26:c.name="y_only_terminal_exhaustion";c.variables={"","v",""};c.times={0,1,2,2,3};break;
    default:throw std::runtime_error("Unknown environmental DVL case");
  }
  return c;
}
struct Point {double time;V coordinates;double value;};
using Variables=std::array<std::vector<Point>,3>;
V Coordinates(const gz::math::SphericalCoordinates& origin,const V& p,gz::math::SphericalCoordinates::CoordinateType reference)
{
  const auto result=origin.PositionTransform(gz::math::CoordinateVector3::Metric(p),gz::math::SphericalCoordinates::GLOBAL,reference);
  if(!result)throw std::runtime_error("Coordinate transform unavailable");
  if(result->IsSpherical())return {result->Lat()->Radian(),result->Lon()->Radian(),*result->Z()};
  return *result->AsMetricVector();
}
Variables Points(const EnvironmentCase& c,const gz::math::SphericalCoordinates& origin,double addition)
{
  Variables out;V center=Coordinates(origin,{0,0,-40},c.reference),extent(200,200,200);
  if(c.reference==gz::math::SphericalCoordinates::SPHERICAL)extent={.01,.01,200};
  if(c.outside)center.X(center.X()+1000);
  for(int axis=0;axis<3;++axis)
  {
    std::vector<double> times={0,1,2};
    if(c.differentTimes&&axis==2)times={0,2,4};
    if(c.singleSlice)times={0};if(c.beforeData)times={10,20};
    if(c.exhaustedY&&axis==1)times={0};
    for(double time:times)for(int x=0;x<3;++x)for(int y=0;y<3;++y)for(int z=0;z<3;++z)
    {
      if(c.sparse&&x==1&&y==1&&z==1)continue;
      const double offsets[]={-1,-.1,1};
      V p=center+V(extent.X()*offsets[x],extent.Y()*offsets[y],extent.Z()*offsets[z]);
      if(c.degreePoints){p.X(p.X()*180/M_PI);p.Y(p.Y()*180/M_PI);}
      out[axis].push_back({time,p,addition+1+axis*2+.2*time*time+.1*x+.2*y+.3*z});
    }
  }
  return out;
}
void WriteDataset(std::ostream& out,const EnvironmentCase& c,const Variables& fields,int kind)
{
  out<<"{\"reference\":"<<int(c.reference)<<",\"static_time\":"<<(c.staticTime?"true":"false")<<",\"degrees_metadata\":"<<(c.degreesMetadata?"true":"false")<<",\"variables\":[";
  bool first=true;
  for(int axis=0;axis<3;++axis)
  {
    if(kind==2&&axis==1)continue;
    if(!first)out<<',';first=false;
    out<<"{\"name\":\""<<(kind==3&&axis==0?'U':"uvw"[axis])<<"\",\"points\":[";
    for(size_t i=0;i<fields[axis].size();++i)
    {if(i)out<<',';const auto& p=fields[axis][i];out<<"{\"time\":"<<p.time<<",\"coordinates\":";Vec(out,p.coordinates);out<<",\"value\":"<<p.value<<'}';}
    out<<"]}";
  }
  out<<"]}";
}
auto MakeEnvironment(const EnvironmentCase& c,const Variables& fields,int kind)
{
  gz::sensors::EnvironmentalData::FrameT data;
  for(int axis=0;axis<3;++axis)
  {
    if(kind==2&&axis==1)continue;
    gz::math::InMemoryTimeVaryingVolumetricGridFactory<double,double> grid;
    for(const auto& p:fields[axis])grid.AddPoint(p.time,p.coordinates,p.value);
    data[std::string(1,kind==3&&axis==0?'U':"uvw"[axis])]=grid.Build();
  }
  return gz::sensors::EnvironmentalData::MakeShared(std::move(data),c.reference,
    c.degreesMetadata?gz::sensors::EnvironmentalData::ReferenceUnits::DEGREES:gz::sensors::EnvironmentalData::ReferenceUnits::RADIANS,c.staticTime);
}
int main(int argc,char** argv)
{
  if(argc!=3)throw std::runtime_error("Expected output path and case index");
  const auto c=Scenario(std::stoi(argv[2]));
  const auto origin=gz::math::SphericalCoordinates(gz::math::SphericalCoordinates::EARTH_WGS84,
    gz::math::Angle(47.397742*M_PI/180),gz::math::Angle(8.545594*M_PI/180),489.4,gz::math::Angle(.7));
  const auto fields=Points(c,origin,0),replacementFields=Points(c,origin,10);
  auto environment=MakeEnvironment(c,fields,0),replacement=MakeEnvironment(c,replacementFields,c.replacement);
  std::ofstream out(argv[1]);out<<std::setprecision(17)<<"{\"gz_sensors_version\":\""<<GZ_SENSORS_VERSION_FULL<<"\",\"name\":\""<<c.name<<"\",\"variables\":[";
  for(int i=0;i<3;++i){if(i)out<<',';out<<std::quoted(c.variables[i]);}
  out<<"],\"origin_deg_m\":[47.397742,8.545594,489.4],\"heading_rad\":0.7,\"position\":";Vec(out,c.position);
  out<<",\"rpy\":";Vec(out,c.rpy);out<<",\"velocity\":";Vec(out,c.velocity);
  out<<",\"both_modes\":"<<(c.bothModes?"true":"false")<<",\"dataset\":";WriteDataset(out,c,fields,0);
  out<<",\"replacement_kind\":"<<c.replacement<<",\"replacement\":";WriteDataset(out,c,replacementFields,c.replacement);
  Case base;base.bottom=c.bothModes?"always":"never";base.water="always";
  const std::string name="dvl_environment";auto config=Config(base,name,c.variables);
  auto vars=config->GetElement("gz:dvl")->GetElement("tracking")->GetElement("water_mass_mode")->GetElement("water_velocity");
  for(int i=0;i<3;++i)
  {
    const std::string key(1,"xyz"[i]);
    const auto actual=vars->HasElement(key)?vars->Get<std::string>(key):std::string{};
    if(actual!=c.variables[i])throw std::runtime_error("SDF did not retain the requested axis binding");
  }
  gz::sensors::Manager manager;auto* sensor=manager.CreateSensor<gz::sensors::DopplerVelocityLog>(config);
  out<<",\"factory_created\":"<<(sensor?"true":"false");
  if(!sensor){out<<",\"config_accepted\":false,\"steps\":[]}\n";return 0;}
  auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Ogre2 unavailable");
  auto scene=engine->CreateScene(name);auto root=scene->RootVisual();scene->SetAmbientLight(1,1,1);
  sensor->SetEntity(200);sensor->SetScene(scene);sensor->SetManualSceneUpdate(true);
  // Beam resources can exist after tracking validation fails; only Update
  // establishes whether initialization actually succeeded.
  out<<",\"render_resources_created\":"<<(!sensor->RenderingSensors().empty()?"true":"false");
  bool accepted=true;
  auto device=scene->CreateVisual();device->SetLocalPose({c.position,Q(c.rpy)});root->AddChild(device);
  for(auto r:sensor->RenderingSensors())device->AddChild(r);
  gz::sensors::WorldState state;state.origin=origin;state.kinematics[200].pose={c.position,Q(c.rpy)};state.kinematics[200].linearVelocity=c.velocity;
  gz::rendering::VisualPtr floor;
  if(c.bothModes)
  {
    floor=scene->CreateVisual();floor->AddGeometry(scene->CreatePlane());floor->SetLocalScale(1000,1000,1);
    floor->SetUserData("gazebo-entity",uint64_t(100));root->AddChild(floor);
  }
  sensor->SetEnvironmentalData(*environment);
  std::mutex mutex;std::condition_variable ready;std::vector<gz::msgs::DVLVelocityTracking> messages;gz::transport::Node node;
  std::function<void(const gz::msgs::DVLVelocityTracking&)> callback=[&](const auto& message){std::lock_guard<std::mutex> lock(mutex);messages.push_back(message);ready.notify_one();};
  node.Subscribe(sensor->Topic(),callback);
  const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
  while(!sensor->HasConnections()&&std::chrono::steady_clock::now()<deadline)std::this_thread::sleep_for(std::chrono::milliseconds(1));
  if(!sensor->HasConnections())throw std::runtime_error("Transport connection timeout");
  out<<",\"steps\":[";
  for(size_t step=0;step<c.times.size();++step)
  {
    if(step)out<<',';const double time=c.times[step];
    const bool replace=step==2&&c.replacement!=0;if(replace)sensor->SetEnvironmentalData(*replacement);
    if(c.bothModes)
    {
      state.kinematics[100].pose={{.5*time,-.2*time,-80+.1*time},Q(0,0,.03*time)};
      state.kinematics[100].linearVelocity={.5,-.2,.1};state.kinematics[100].angularVelocity={0,0,.03};
      floor->SetLocalPose(state.kinematics[100].pose);
    }
    sensor->SetWorldState(state);const auto now=std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(time));
    size_t start;{std::lock_guard<std::mutex> lock(mutex);start=messages.size();}
    out<<"{\"time\":"<<time<<",\"replacement\":"<<(replace?"true":"false");
    if(c.bothModes){out<<",\"target_position\":";Vec(out,state.kinematics[100].pose.Pos());out<<",\"target_rpy\":";Vec(out,state.kinematics[100].pose.Rot().Euler());out<<",\"target_velocity\":";Vec(out,state.kinematics[100].linearVelocity);out<<",\"target_angular\":";Vec(out,state.kinematics[100].angularVelocity);}
    out.flush(); // Preserve the attempted boundary if the upstream library crashes.
    std::string exception;
    scene->PreRender();const bool updated=sensor->Update(now);scene->PostRender();
    out<<",\"render_update\":"<<(updated?"true":"false");out.flush();
    if(!updated){accepted=false;out<<",\"exception\":\"\",\"messages\":[]}";break;}
    try {sensor->PostUpdate(now);}catch(const std::bad_optional_access& e){exception=e.what();}
    out<<",\"exception\":"<<std::quoted(exception)<<",\"messages\":[";
    if(exception.empty())
    {
      const int expected=c.bothModes?2:1;std::unique_lock<std::mutex> lock(mutex);
      if(!ready.wait_for(lock,std::chrono::seconds(5),[&]{return messages.size()>=start+expected;}))throw std::runtime_error("DVL publication timeout");
      if(messages.size()!=start+expected)throw std::runtime_error("Unexpected publication count");
      for(int i=0;i<expected;++i){if(i)out<<',';Message(out,messages[start+i]);}
    }
    out<<"]}";out.flush();if(!exception.empty())break;
  }
  out<<"],\"config_accepted\":"<<(accepted?"true":"false")<<"}\n";node.Unsubscribe(sensor->Topic());
  for(auto r:sensor->RenderingSensors()){device->RemoveChild(r);scene->DestroySensor(r);}
  scene->DestroyVisual(device);manager.Remove(sensor->Id());engine->DestroyScene(scene);gz::rendering::unloadEngine(engine->Name());
}
