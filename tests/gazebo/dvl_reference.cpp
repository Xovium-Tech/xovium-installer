// Actual pinned DVL + Ogre2 measurements; geometry and kinematic states are prescribed.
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
  o<<"{\"has_velocity\":"<<(m.has_velocity()?"true":"false")<<",\"has_target\":"<<(m.has_target()?"true":"false")<<",\"target_type\":"<<m.target().type()<<",\"range\":"<<m.target().range().mean()<<",\"range_variance\":"<<m.target().range().variance()<<",\"velocity\":";Vec(o,gz::msgs::Convert(m.velocity().mean()));o<<",\"covariance\":";Cov(o,m.velocity().covariance());o<<",\"beams\":[";
  for(int i=0;i<m.beams_size();++i){if(i)o<<',';const auto& b=m.beams(i);o<<"{\"id\":"<<b.id()<<",\"locked\":"<<(b.locked()?"true":"false")<<",\"range\":"<<b.range().mean()<<",\"range_variance\":"<<b.range().variance()<<",\"velocity\":";Vec(o,gz::msgs::Convert(b.velocity().mean()));o<<",\"covariance\":";Cov(o,b.velocity().covariance());o<<'}';}o<<"]}";
}
sdf::ElementPtr Config(const Case& c,const std::string& name)
{
  std::ostringstream s;s<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='"<<name<<"' type='custom' gz:type='dvl'><topic>/xovium_reference/"<<name<<"</topic><gz:dvl><type>piston</type><arrangement degrees='true'>";
  for(int i=0;i<4;++i)s<<"<beam id='"<<i+1<<"'><aperture>2</aperture><rotation>"<<45+90*i<<"</rotation><tilt>30</tilt></beam>";
  s<<"</arrangement><tracking><bottom_mode><when>"<<c.bottom<<"</when><noise type='gaussian'><mean>"<<c.bottomMean<<"</mean><stddev>"<<c.bottomStd<<"</stddev></noise></bottom_mode><water_mass_mode><when>"<<c.water<<"</when><noise type='gaussian'><mean>"<<c.waterMean<<"</mean><stddev>"<<c.waterStd<<"</stddev></noise><water_velocity><x>u</x><y>v</y><z>w</z></water_velocity><boundaries><near>20</near><far>60</far></boundaries><bins>5</bins></water_mass_mode></tracking><resolution>0.01</resolution><minimum_range>0.1</minimum_range><maximum_range>100</maximum_range><reference_frame>0 0 0 "<<c.reference.X()<<' '<<c.reference.Y()<<' '<<c.reference.Z()<<"</reference_frame></gz:dvl></sensor></link></model></sdf>";
  sdf::SDFPtr dom(new sdf::SDF);sdf::init(dom);if(!sdf::readString(s.str(),dom))throw std::runtime_error("DVL SDF parse failed");return dom->Root()->GetElement("model")->GetElement("link")->GetElement("sensor");
}
int main(int argc,char** argv)
{
  if(argc!=3)throw std::runtime_error("Expected output JSON path and case index (one scene per process avoids Ogre2 recreation bug)");
  const int selected=std::stoi(argv[2]);
  gz::math::Rand::Seed(12345);auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Pinned Ogre2 rendering unavailable");
  std::vector<Case> cases;Case c;cases.push_back(c);
  c.name="velocity";c.velocity={1,2,.5};cases.push_back(c);
  c.name="moving_target";c.targetVelocity={.5,-.2,.1};c.targetAngular={0,0,.03};cases.push_back(c);
  c=Case{};c.name="rotated_sensor";c.depth=40;c.rpy={.2,-.1,.7};c.velocity={1,2,.5};cases.push_back(c);
  c=Case{};c.name="reference_rotation";c.velocity={1,2,.5};c.reference={.2,.3,.5};cases.push_back(c);
  c=Case{};c.name="no_bottom";c.depth=150;cases.push_back(c);
  c=Case{};c.name="one_beam";c.velocity={1,2,.5};c.patches=1;cases.push_back(c);
  c.name="three_beams";c.patches=3;cases.push_back(c);
  c=Case{};c.name="bottom_mean";c.bottomMean=.02;cases.push_back(c);
  c=Case{};c.name="bottom_covariance";c.bottomStd=.02;cases.push_back(c);
  c=Case{};c.name="water_current";c.bottom="never";c.water="always";cases.push_back(c);
  c.name="water_shear";c.gradient={.01,-.005,.002};cases.push_back(c);
  c.name="water_time";c.timeSlope={.003,-.001,.002};cases.push_back(c);
  c=Case{};c.name="water_noise_discarded";c.bottom="never";c.water="always";c.waterMean=3;c.waterStd=.2;cases.push_back(c);
  c=Case{};c.name="water_obstructed";c.depth=10;c.bottom="never";c.water="always";cases.push_back(c);
  c=Case{};c.name="water_missing";c.bottom="never";c.water="always";c.environment=false;cases.push_back(c);
  c=Case{};c.name="best_bottom";c.bottom="best";c.water="best";c.bottomStd=.001;c.waterStd=.01;cases.push_back(c);
  c.name="best_water";c.bottomStd=.01;c.waterStd=.001;cases.push_back(c);
  c=Case{};c.name="both_modes";c.water="always";cases.push_back(c);
  c.name="best_no_bottom";c.bottom="best";c.water="best";c.depth=150;cases.push_back(c);
  std::ofstream out(argv[1]);out<<std::setprecision(17)<<"{\"gz_sensors_version\":\""<<GZ_SENSORS_VERSION_FULL<<"\",\"scenarios\":[";bool first=true;int index=0;
  for(const auto& p:cases)
  {
    if(index++!=selected)continue;
    const auto name="dvl_"+std::to_string(selected);auto scene=engine->CreateScene(name);scene->SetAmbientLight(1,1,1);auto root=scene->RootVisual();auto sand=scene->CreateMaterial();sand->SetAmbient(.5,.5,.5);sand->SetDiffuse(.5,.5,.5);
    gz::sensors::WorldState state;state.kinematics[100].pose={{0,0,-p.depth},Q::Identity};state.kinematics[100].linearVelocity=p.targetVelocity;state.kinematics[100].angularVelocity=p.targetAngular;
    for(int i=0;i<(p.patches==4?1:p.patches);++i)
    {
      auto floor=scene->CreateVisual();floor->AddGeometry(scene->CreatePlane());floor->SetMaterial(sand);
      const V centers[]={{-32.66,32.66,-p.depth},{32.66,32.66,-p.depth},{32.66,-32.66,-p.depth}};
      floor->SetLocalPosition(p.patches==4?V(0,0,-p.depth):centers[i]);floor->SetLocalScale(p.patches==4?V(1000,1000,1):V(20,20,1));floor->SetUserData("gazebo-entity",uint64_t(100));root->AddChild(floor);
    }
    {
      gz::sensors::Manager manager;auto* sensor=manager.CreateSensor<gz::sensors::DopplerVelocityLog>(Config(p,name));if(!sensor)throw std::runtime_error("DVL load failed");sensor->SetEntity(200);sensor->SetScene(scene);sensor->SetManualSceneUpdate(true);
      auto device=scene->CreateVisual();device->SetLocalPose({V::Zero,Q(p.rpy)});root->AddChild(device);for(auto r:sensor->RenderingSensors())device->AddChild(r);
      state.kinematics[200].pose={V::Zero,Q(p.rpy)};state.kinematics[200].linearVelocity=p.velocity;sensor->SetWorldState(state);
      gz::sensors::EnvironmentalData::FrameT data;
      for(int axis=0;axis<3;++axis){gz::math::InMemoryTimeVaryingVolumetricGridFactory<double,double> grid;for(double time:{0.,1000.})for(double z:{-1000.,1000.})for(double y:{-1000.,1000.})for(double x:{-1000.,1000.})grid.AddPoint(time,{x,y,z},p.current[axis]+p.gradient[axis]*z+p.timeSlope[axis]*time);data[std::string(1,"uvw"[axis])]=grid.Build();}
      auto environment=gz::sensors::EnvironmentalData::MakeShared(std::move(data),gz::math::SphericalCoordinates::GLOBAL,gz::sensors::EnvironmentalData::ReferenceUnits::RADIANS,true);if(p.environment)sensor->SetEnvironmentalData(*environment);
      std::mutex mutex;std::condition_variable ready;std::vector<gz::msgs::DVLVelocityTracking> messages;gz::transport::Node node;
      std::function<void(const gz::msgs::DVLVelocityTracking&)> callback=[&](const auto& m){std::lock_guard<std::mutex> lock(mutex);messages.push_back(m);ready.notify_one();};node.Subscribe(sensor->Topic(),callback);
      const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);while(!sensor->HasConnections()&&std::chrono::steady_clock::now()<deadline)std::this_thread::sleep_for(std::chrono::milliseconds(1));if(!sensor->HasConnections())throw std::runtime_error("DVL connection timeout");
      const auto now=std::chrono::seconds(100);scene->PreRender();if(!sensor->Update(now))throw std::runtime_error("DVL render failed");scene->PostRender();sensor->PostUpdate(now);
      const int expected=p.bottom=="always"&&p.water=="always"?2:1;
      {std::unique_lock<std::mutex> lock(mutex);if(!ready.wait_for(lock,std::chrono::seconds(5),[&]{return int(messages.size())>=expected;}))throw std::runtime_error("DVL message timeout: "+p.name);}
      // Exercise the actual estimator/noise implementation repeatedly on the same
      // rendered static targets. Await every publication to detect transport loss.
      constexpr int noiseSamples=10000;
      if(p.name=="bottom_covariance")for(int sample=0;sample<noiseSamples;++sample)
      {
        sensor->PostUpdate(now+std::chrono::milliseconds(sample+1));
        std::unique_lock<std::mutex> lock(mutex);
        if(!ready.wait_for(lock,std::chrono::seconds(5),[&]{return int(messages.size())>=sample+2;}))throw std::runtime_error("DVL noise message lost");
      }
      if(!first)out<<',';first=false;out<<"{\"name\":\""<<p.name<<"\",\"depth\":"<<p.depth<<",\"patches\":"<<p.patches<<",\"bottom_mode\":\""<<p.bottom<<"\",\"water_mode\":\""<<p.water<<"\",\"bottom_mean\":"<<p.bottomMean<<",\"bottom_stddev\":"<<p.bottomStd<<",\"water_mean\":"<<p.waterMean<<",\"water_stddev\":"<<p.waterStd<<",\"environment\":"<<(p.environment?"true":"false");
      for(const auto& v:std::vector<std::pair<const char*,V>>{{"velocity",p.velocity},{"target_velocity",p.targetVelocity},{"target_angular",p.targetAngular},{"rpy",p.rpy},{"reference",p.reference},{"current",p.current},{"gradient",p.gradient},{"time_slope",p.timeSlope}}){out<<",\""<<v.first<<"\":";Vec(out,v.second);}
      out<<",\"messages\":[";for(int i=0;i<expected;++i){if(i)out<<',';Message(out,messages[i]);}out<<']';
      if(p.name=="bottom_covariance")
      {
        V mean;std::array<double,9> rss{};
        for(int i=0;i<noiseSamples;++i)
        {
          const V value=gz::msgs::Convert(messages[i+1].velocity().mean());const V delta=value-mean;mean+=delta/(i+1);const V after=value-mean;
          for(int row=0;row<3;++row)for(int col=0;col<3;++col)rss[3*row+col]+=delta[row]*after[col];
        }
        out<<",\"noise_stats\":{\"count\":"<<noiseSamples<<",\"mean\":";Vec(out,mean);out<<",\"covariance\":[";
        for(int i=0;i<9;++i){if(i)out<<',';out<<rss[i]/(noiseSamples-1);}out<<"]}";
      }
      out<<'}';out.flush();
      node.Unsubscribe(sensor->Topic());
      for(auto r:sensor->RenderingSensors()){device->RemoveChild(r);scene->DestroySensor(r);}
      scene->DestroyVisual(device);manager.Remove(sensor->Id());
    }
    engine->DestroyScene(scene);std::cerr<<"DVL reference passed: "<<p.name<<'\n';
  }
  out<<"]}\n";gz::rendering::unloadEngine(engine->Name());
}
