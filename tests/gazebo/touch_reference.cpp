// Execute the actual pinned system to investigate timing before implementing UE behavior.
#include <gz/sim/SystemLoader.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/transport/Node.hh>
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
namespace s=gz::sim;namespace c=s::components;
struct Step{int64_t time;int target,other;bool pause=false;int command=0;};
void Run(std::ostream& out,int number,const char* name,double duration,bool initial,const std::vector<Step>& steps,const char* targetFilter="green",const char* selectedCollision="",bool reverse=false)
{
 s::EntityComponentManager ecm;s::EventManager events;s::SystemLoader loader;
 auto entity=[&](const char* n,s::Entity parent){auto e=ecm.CreateEntity();ecm.CreateComponent(e,c::Name(n));if(parent){ecm.SetParentEntity(e,parent);ecm.CreateComponent(e,c::ParentEntity(parent));}return e;};
 auto w=entity("touch_reference",0);ecm.CreateComponent(w,c::World());
 auto model=entity("vehicle",w);ecm.CreateComponent(model,c::Model());auto link=entity("body",model);ecm.CreateComponent(link,c::Link());
 auto own=entity("sensor_surface",link);ecm.CreateComponent(own,c::Collision());
 auto own2=entity("second_surface",link);ecm.CreateComponent(own2,c::Collision());
 auto targetModel=entity("green_target",w);ecm.CreateComponent(targetModel,c::Model());auto targetLink=entity("body",targetModel);ecm.CreateComponent(targetLink,c::Link());
 auto target=entity("surface",targetLink);ecm.CreateComponent(target,c::Collision());auto other=entity("unrelated",w);ecm.CreateComponent(other,c::Collision());
 const auto ns="xovium_touch_probe_"+std::to_string(number);std::ostringstream xml;
 xml<<"<sdf version='1.12'><world name='w'><plugin filename='gz-sim-touchplugin-system' name='gz::sim::systems::TouchPlugin'><target>"<<targetFilter<<"</target><time>"<<std::setprecision(17)<<duration<<"</time><namespace>"<<ns<<"</namespace><enabled>"<<(initial?"true":"false")<<"</enabled><create_contact_sensor_for_collision>true</create_contact_sensor_for_collision><collision>"<<selectedCollision<<"</collision></plugin></world></sdf>";
 sdf::SDFPtr doc(new sdf::SDF);sdf::init(doc);if(!sdf::readString(xml.str(),doc))throw std::runtime_error("SDF failure");
 auto plugin=loader.LoadPlugin(sdf::Plugin("gz-sim-touchplugin-system","gz::sim::systems::TouchPlugin",""));if(!plugin)throw std::runtime_error("load failure");
 auto* conf=(*plugin)->QueryInterface<s::ISystemConfigure>();auto* pre=(*plugin)->QueryInterface<s::ISystemPreUpdate>();auto* post=(*plugin)->QueryInterface<s::ISystemPostUpdate>();auto* reset=(*plugin)->QueryInterface<s::ISystemReset>();
 conf->Configure(model,doc->Root()->GetElement("world")->GetElement("plugin"),ecm,events);s::UpdateInfo info;pre->PreUpdate(info,ecm);
 gz::transport::Node node;std::mutex mutex;std::condition_variable cv;std::vector<bool> inbox;
 std::function<void(const gz::msgs::Boolean&)> receive=[&](const auto& m){std::lock_guard<std::mutex> lock(mutex);inbox.push_back(m.data());cv.notify_all();};
 if(!node.Subscribe("/"+ns+"/touched",receive))throw std::runtime_error("subscription failure");std::this_thread::sleep_for(std::chrono::milliseconds(250));
 out<<"{\"target_filter\":"<<std::quoted(targetFilter)<<",\"selected_collision\":"<<std::quoted(selectedCollision)<<",\"reverse\":"<<(reverse?"true":"false")<<",\"name\":"<<std::quoted(name)<<",\"duration_seconds\":"<<duration<<",\"initial_enabled\":"<<(initial?"true":"false")<<",\"target_scoped\":"<<std::quoted(s::scopedName(target,ecm))<<",\"steps\":[";int64_t previous=0;bool comma=false;
 for(const auto& x:steps)
 {
  info.simTime=std::chrono::microseconds(x.time);info.dt=std::chrono::microseconds(x.time-previous);info.paused=x.pause;previous=x.time;
  if(x.command==4){target=entity("late_green_target",w);ecm.CreateComponent(target,c::Collision());}
  else if(x.command==3)reset->Reset(info,ecm);
  else if(x.command){gz::msgs::Boolean request;request.set_data(x.command==1);if(!node.Request("/"+ns+"/enable",request))throw std::runtime_error("enable failure");std::this_thread::sleep_for(std::chrono::milliseconds(100));}
  for(auto body:{own,own2})
  {
   gz::msgs::Contacts contacts;
   if(x.target&&((x.target!=3&&body==own)||x.target==2||(x.target==3&&body==own2))){auto* p=contacts.add_contact();p->mutable_collision1()->set_id(reverse?target:body);p->mutable_collision2()->set_id(reverse?body:target);}
   if(x.other&&body==own){auto* p=contacts.add_contact();p->mutable_collision1()->set_id(body);p->mutable_collision2()->set_id(other);}
   ecm.SetComponentData<c::ContactSensorData>(body,contacts);
  }
  pre->PreUpdate(info,ecm);{std::lock_guard<std::mutex> lock(mutex);inbox.clear();}post->PostUpdate(info,ecm);
  {std::unique_lock<std::mutex> lock(mutex);cv.wait_for(lock,std::chrono::milliseconds(100));
   if(comma)out<<',';comma=true;out<<"{\"target_path\":"<<std::quoted(s::scopedName(target,ecm))<<",\"time_us\":"<<x.time<<",\"target_contacts\":"<<x.target<<",\"other_contact\":"<<(x.other?"true":"false")<<",\"paused\":"<<(x.pause?"true":"false")<<",\"command\":"<<x.command<<",\"events\":[";for(size_t i=0;i<inbox.size();++i){if(i)out<<',';out<<(inbox[i]?"true":"false");}out<<"]}";
  }
 }
 node.Unsubscribe("/"+ns+"/touched");out<<"]}";
}
int main(int argc,char** argv)
{
 if(argc!=2)throw std::runtime_error("output required");std::ofstream out(argv[1]);out<<std::setprecision(17)<<"{\"actual_plugin\":\"gz-sim-touchplugin-system 10.5.0\",\"cases\":[";
 Run(out,0,"strict_boundary_and_zero_sentinel",1,true,{{0,1,0},{4000,1,0},{1004000,1,0},{1004001,1,0},{2000000,1,0}});out<<',';
 Run(out,1,"unrelated_contact_not_exclusive",.01,true,{{4000,1,1},{14000,1,1},{18000,1,1},{22000,1,1}});out<<',';
 Run(out,2,"gap_restarts_timer",.01,true,{{4000,1,0},{8000,0,1},{12000,1,0},{20000,1,0},{24000,1,0}});out<<',';
 Run(out,3,"pause_does_not_reset",.01,true,{{4000,1,0},{8000,0,0,true},{12000,1,0},{16000,1,0}});out<<',';
 Run(out,4,"enable_reset_and_single_shot",.01,false,{{4000,1,0},{16000,1,0},{20000,1,0,false,1},{32000,1,0},{36000,1,0},{40000,1,0,false,1},{52000,1,0},{56000,1,0,false,3},{68000,1,0}});out<<',';
 Run(out,5,"reset_initially_enabled",.01,true,{{4000,1,0},{16000,1,0},{20000,1,0,false,3},{32000,1,0}});out<<',';
 Run(out,6,"zero_duration",0,true,{{4000,2,0},{8000,2,0},{12000,2,0}});out<<',';
 Run(out,7,"negative_duration",-.001,true,{{4000,1,0},{8000,1,0}});out<<',';
 Run(out,8,"target_case_sensitive",.01,true,{{4000,1,0},{20000,1,0}},"GREEN");out<<',';
 Run(out,9,"own_collision_matches_target",.01,true,{{4000,1,0},{20000,1,0}},"sensor_surface");out<<',';
 Run(out,10,"target_first_collision",.01,true,{{4000,1,1},{20000,1,1}},"green","",true);out<<',';
 Run(out,11,"selected_second_collision",.01,true,{{4000,1,0},{20000,1,0},{24000,3,0},{40000,3,0}},"green","second_surface");out<<',';
 Run(out,12,"disabled_then_rearmed",.01,true,{{4000,1,0},{8000,1,0,false,2},{20000,1,0},{24000,1,0,false,1},{32000,1,0},{36000,1,0}});out<<',';
 Run(out,13,"no_contact",.01,true,{{4000,0,1},{20000,0,1},{40000,0,0}});out<<',';
 Run(out,14,"scoped_collision_selection",.01,true,{{4000,1,0},{20000,1,0}},"green","world/touch_reference/model/vehicle/link/body/collision/sensor_surface");out<<',';
 Run(out,15,"rearm_restarts_active_timer",.01,true,{{4000,1,0},{12000,1,0,false,1},{20000,1,0},{24000,1,0}});out<<',';
 Run(out,16,"late_target_creation",.01,true,{{4000,1,0},{20000,1,0},{24000,1,0,false,4},{40000,1,0}},"late_green");out<<',';
 Run(out,17,"alternate_targets_without_gap",.01,true,{{4000,1,0},{8000,1,0,false,4},{16000,1,0}});out<<',';
 Run(out,18,"nonzero_epoch_floating_boundary",.02,true,{{1296000,1,0},{1316000,1,0},{1320000,1,0}});out<<"]}\n";
}
