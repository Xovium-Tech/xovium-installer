// Execute the pinned, unmodified logical audio helpers and actual loaded system.
#include "LogicalAudio.hh"
#include <gz/sim/SystemLoader.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <sdf/Plugin.hh>
#include <sdf/sdf.hh>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <vector>
#include <stdexcept>
namespace sim=gz::sim;namespace la=sim::logical_audio;namespace c=sim::components;
using P=gz::math::Pose3d;using V=gz::math::Vector3d;
void Vec(std::ostream& o,const V& v){o<<'['<<v.X()<<','<<-v.Y()<<','<<-v.Z()<<']';}
int main(int argc,char** argv)
{
 if(argc!=2)throw std::runtime_error("output path required");std::ofstream out(argv[1]);out<<std::setprecision(17)<<"{\"gz_sim_version\":\"10.5.0\",\"numeric\":[";bool comma=false;
 for(bool playing:{false,true})for(double volume:{0.,.000009999,.00001,.2,1.})for(double inner:{0.,1.,3.})for(double span:{.1,2.,100.})for(double fraction:{0.,.5,.999999,1.,1.000001,2.})
 {
  const double far=inner+span,dist=fraction*far;const P source(23,-41,6,.2,-.3,.7);const P target=source*P(dist,0,0,-.5,.1,.2);
  const double level=la::computeVolume(playing,la::AttenuationFunction::LINEAR,la::AttenuationShape::SPHERE,volume,inner,far,source,target);
  for(double threshold:{0.,.00001,.1,.5,1.}){if(comma)out<<',';comma=true;out<<"{\"playing\":"<<(playing?"true":"false")<<",\"volume\":"<<volume<<",\"inner\":"<<inner<<",\"far\":"<<far<<",\"threshold\":"<<threshold<<",\"source_ned\":";Vec(out,source.Pos());out<<",\"target_ned\":";Vec(out,target.Pos());out<<",\"level\":"<<level<<",\"detected\":"<<(la::detect(level,threshold)?"true":"false")<<'}';}
 }
 out<<"],\"normalization\":[";comma=false;
 for(double inner:{-3.,0.,2.})for(double far:{-1.,0.,2.,5.})for(double volume:{-1.,0.,.7,1.,2.})
 {double a=inner,b=far,v=volume;la::validateInnerRadiusAndFalloffDistance(a,b);la::validateVolumeLevel(v);if(comma)out<<',';comma=true;out<<'['<<inner<<','<<far<<','<<volume<<','<<a<<','<<b<<','<<v<<']';}
 sim::EntityComponentManager ecm;sim::EventManager events;sim::SystemLoader loader;
 auto world=ecm.CreateEntity();ecm.CreateComponent(world,c::World());ecm.CreateComponent(world,c::Name("audio_reference"));
 auto parent=ecm.CreateEntity();ecm.CreateComponent(parent,c::Model());ecm.CreateComponent(parent,c::Name("vehicle"));ecm.CreateComponent(parent,c::ParentEntity(world));ecm.CreateComponent(parent,c::Pose(P::Zero));ecm.SetParentEntity(parent,world);
 const std::string xml="<sdf version='1.12'><world name='w'><plugin filename='gz-sim-logicalaudiosensorplugin-system' name='gz::sim::systems::LogicalAudioSensorPlugin'><source><id>1</id><pose>0 0 0 0 0 0</pose><attenuation_function>linear</attenuation_function><attenuation_shape>sphere</attenuation_shape><inner_radius>1</inner_radius><falloff_distance>8</falloff_distance><volume_level>.8</volume_level><playing>false</playing><play_duration>1</play_duration></source><source><id>2</id><pose>3 0 0 0 0 0</pose><attenuation_function>linear</attenuation_function><attenuation_shape>sphere</attenuation_shape><inner_radius>0</inner_radius><falloff_distance>6</falloff_distance><volume_level>.5</volume_level><playing>true</playing><play_duration>0</play_duration></source><microphone><id>0</id><pose>2 0 0 0 0 0</pose><volume_threshold>.1</volume_threshold></microphone></plugin></world></sdf>";
 sdf::SDFPtr doc(new sdf::SDF);sdf::init(doc);if(!sdf::readString(xml,doc))throw std::runtime_error("SDF parse failed");auto element=doc->Root()->GetElement("world")->GetElement("plugin");
 auto system=loader.LoadPlugin(sdf::Plugin("gz-sim-logicalaudiosensorplugin-system","gz::sim::systems::LogicalAudioSensorPlugin",""));if(!system)throw std::runtime_error("system load failed");
 auto* configure=(*system)->QueryInterface<sim::ISystemConfigure>();auto* pre=(*system)->QueryInterface<sim::ISystemPreUpdate>();auto* post=(*system)->QueryInterface<sim::ISystemPostUpdate>();if(!configure||!pre||!post)throw std::runtime_error("missing interface");configure->Configure(parent,element,ecm,events);
 sim::Entity mic=sim::kNullEntity,source=sim::kNullEntity;ecm.Each<c::LogicalMicrophone>([&](const auto& entity,const auto*){mic=entity;return true;});ecm.Each<c::LogicalAudioSource>([&](const auto& entity,const auto* value){if(value->Data().id==1)source=entity;return true;});if(!mic||!source)throw std::runtime_error("missing authored entities");
 const auto topic=sim::topicFromScopedName(mic,ecm,true)+"/detection",service=sim::topicFromScopedName(source,ecm,true);gz::transport::Node node;std::mutex mutex;std::condition_variable cv;std::vector<gz::msgs::Double> inbox;
 std::function<void(const gz::msgs::Double&)> receive=[&](const auto& m){std::lock_guard<std::mutex> lock(mutex);inbox.push_back(m);cv.notify_all();};if(!node.Subscribe(topic,receive))throw std::runtime_error("subscribe failed");std::this_thread::sleep_for(std::chrono::milliseconds(300));
 auto request=[&](const char* command){gz::msgs::Boolean response;bool result=false;if(!node.Request(service+"/"+command,2000,response,result)||!result||!response.data())throw std::runtime_error("service failed");};
 const int64_t times[]={4000,8000,500000,1008000,1008001,2000000,2004000,2100000,3000000,3004000,3004000,4004001};
 out<<"],\"timeline\":[";
 for(int i=0;i<12;++i)
 {
  std::string command="none";if(i==1||i==2||i==6||i==8){command="play";request("play");}if(i==5){command="play_stop";request("play");request("stop");}if(i==7){command="stop";request("stop");}
  const P pose(i==8?20:2,i==9?2:0,0,0,0,0);ecm.SetComponentData<c::Pose>(mic,pose);sim::UpdateInfo info;info.simTime=std::chrono::microseconds(times[i]);info.dt=std::chrono::microseconds(4000);info.paused=i==10;pre->PreUpdate(info,ecm);
  size_t expected=0;const auto micPose=sim::worldPose(mic,ecm);const auto threshold=ecm.Component<c::LogicalMicrophone>(mic)->Data().volumeDetectionThreshold;
  ecm.Each<c::LogicalAudioSource,c::LogicalAudioSourcePlayInfo>([&](const auto& entity,const auto* s,const auto* play){const auto& a=s->Data();expected+=la::detect(la::computeVolume(play->Data().playing,a.attFunc,a.attShape,a.emissionVolume,a.innerRadius,a.falloffDistance,sim::worldPose(entity,ecm),micPose),threshold);return true;});
  {std::lock_guard<std::mutex> lock(mutex);inbox.clear();}post->PostUpdate(info,ecm);
  {std::unique_lock<std::mutex> lock(mutex);if(expected&&!cv.wait_for(lock,std::chrono::seconds(2),[&]{return inbox.size()>=expected;}))throw std::runtime_error("transport output missing");if(!expected)cv.wait_for(lock,std::chrono::milliseconds(60));if(inbox.size()!=expected)throw std::runtime_error("transport count mismatch");
   if(i)out<<',';out<<"{\"time_us\":"<<times[i]<<",\"paused\":"<<(info.paused?"true":"false")<<",\"command\":"<<std::quoted(command)<<",\"mic_ned\":";Vec(out,micPose.Pos());out<<",\"sources\":[";bool first=true;
   ecm.Each<c::LogicalAudioSource,c::LogicalAudioSourcePlayInfo>([&](const auto& entity,const auto* s,const auto* play){const auto& a=s->Data();const auto& p=play->Data();if(!first)out<<',';first=false;out<<"{\"id\":"<<a.id<<",\"name\":"<<std::quoted(sim::scopedName(entity,ecm))<<",\"playing\":"<<(p.playing?"true":"false")<<",\"start_us\":"<<std::chrono::duration_cast<std::chrono::microseconds>(p.startTime).count()<<",\"duration_s\":"<<std::chrono::duration_cast<std::chrono::seconds>(p.playDuration).count()<<",\"position_ned\":";Vec(out,sim::worldPose(entity,ecm).Pos());out<<",\"volume\":"<<a.emissionVolume<<",\"inner\":"<<a.innerRadius<<",\"far\":"<<a.falloffDistance<<'}';return true;});
   out<<"],\"detections\":[";first=true;for(const auto& m:inbox){if(!first)out<<',';first=false;out<<"{\"source\":"<<std::quoted(m.header().data(0).key())<<",\"level\":"<<m.data()<<",\"time_us\":"<<m.header().stamp().sec()*1000000LL+m.header().stamp().nsec()/1000<<'}';}out<<"]}";
  }
 }
 node.Unsubscribe(topic);out<<"]}\n";
}
