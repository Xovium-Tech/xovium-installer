// Actual pinned gz-sim Contact system and DART manifolds; no synthetic contacts.
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/contacts.pb.h>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <mutex>
#include <vector>
#include <thread>
struct Inbox
{
 gz::transport::Node node;std::mutex mutex;std::vector<gz::msgs::Contacts> messages;std::string topic;
 explicit Inbox(std::string name):topic(std::move(name)){std::function<void(const gz::msgs::Contacts&)> cb=[this](const auto& m){std::lock_guard<std::mutex> lock(mutex);messages.push_back(m);};if(!node.Subscribe(topic,cb))throw std::runtime_error("subscribe failed");}
 ~Inbox(){node.Unsubscribe(topic);}
};
void Vec(const gz::msgs::Vector3d& v){std::cout<<'['<<v.x()<<','<<v.y()<<','<<v.z()<<']';}
int64_t Stamp(const gz::msgs::Header& h){return h.stamp().sec()*1000000000LL+h.stamp().nsec();}
void Dump(Inbox& in)
{
 std::lock_guard<std::mutex> lock(in.mutex);std::cout<<"{\"messages\":"<<in.messages.size();
 if(!in.messages.empty())
 {
  const auto& m=in.messages.back();std::cout<<",\"first_time_ns\":"<<Stamp(in.messages.front().header())<<",\"last_time_ns\":"<<Stamp(m.header())<<",\"contacts\":[";
  for(int i=0;i<m.contact_size();++i){if(i)std::cout<<',';const auto& c=m.contact(i);std::cout<<"{\"collision1\":"<<std::quoted(c.collision1().name())<<",\"collision2\":"<<std::quoted(c.collision2().name())<<",\"time_ns\":"<<Stamp(c.header())<<",\"points\":[";
   for(int j=0;j<c.position_size();++j){if(j)std::cout<<',';std::cout<<"{\"position\":";Vec(c.position(j));if(j<c.normal_size()){std::cout<<",\"normal\":";Vec(c.normal(j));}if(j<c.depth_size())std::cout<<",\"depth\":"<<c.depth(j);if(j<c.wrench_size()){std::cout<<",\"body1_force\":";Vec(c.wrench(j).body_1_wrench().force());std::cout<<",\"body2_force\":";Vec(c.wrench(j).body_2_wrench().force());}std::cout<<'}';}std::cout<<"]}";
  }std::cout<<']';
 }std::cout<<'}';
}
std::string Collision(const std::string& name,const std::string& pose,const std::string& size)
{return "<collision name='"+name+"'><pose>"+pose+"</pose><geometry><box><size>"+size+"</size></box></geometry></collision>";}
std::string Sensor(const std::string& topic,const std::string& collisions,double rate)
{return "<sensor name='contacts' type='contact'><update_rate>"+std::to_string(rate)+"</update_rate><contact>"+collisions+"<topic>"+topic+"</topic></contact></sensor>";}
int main(int argc,char** argv)
{
 const double dt=argc>1?std::stod(argv[1]):.004,mass=argc>2?std::stod(argv[2]):2,rate=argc>4?std::stod(argv[4]):0;const std::string mode=argc>3?argv[3]:"flat";
 std::ostringstream sdf;sdf<<"<sdf version='1.12'><world name='contact_test'><gravity>0 0 -9.80665</gravity><physics name='p' type='ignored'><max_step_size>"<<dt<<"</max_step_size><real_time_factor>0</real_time_factor></physics><plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/><plugin filename='gz-sim-contact-system' name='gz::sim::systems::Contact'/>";
 sdf<<"<model name='floor'><static>true</static><link name='link'>";
 if(mode=="multiple")sdf<<Collision("left","-.08 0 -.1 0 0 0",".08 20 .2")<<Collision("right",".08 0 -.1 0 0 0",".08 20 .2")<<Sensor("/xovium_contact/floor","<collision>left</collision><collision>right</collision>",rate);
 else sdf<<Collision("surface","0 0 -.1 0 0 0","20 20 .2")<<Sensor("/xovium_contact/floor","<collision>surface</collision>",rate);
 sdf<<"</link></model><model name='body'><pose>0 0 "<<(mode=="separate"?5:.102)<<" 0 0 0</pose><link name='link'><gravity>"<<(mode=="separate"?"false":"true")<<"</gravity><inertial><mass>"<<mass<<"</mass><inertia><ixx>"<<mass*.04/6<<"</ixx><iyy>"<<mass*.04/6<<"</iyy><izz>"<<mass*.04/6<<"</izz></inertia></inertial>"<<Collision("box","0 0 0 0 0 0",".2 .2 .2")<<Sensor("/xovium_contact/body",mode=="missing"?"<collision>missing</collision>":"<collision>box</collision>",rate)<<"</link></model></world></sdf>";
 Inbox body("/xovium_contact/body"),floor("/xovium_contact/floor");gz::sim::ServerConfig cfg;cfg.SetSdfString(sdf.str());cfg.SetUpdateRate(1000);gz::sim::Server server(cfg);if(!server.Run(true,500,false))throw std::runtime_error("server failed");std::this_thread::sleep_for(std::chrono::milliseconds(100));
 std::cout<<std::setprecision(17)<<"{\"dt\":"<<dt<<",\"mass\":"<<mass<<",\"mode\":"<<std::quoted(mode)<<",\"requested_rate_hz\":"<<rate<<",\"steps\":500,\"body\":";Dump(body);std::cout<<",\"floor\":";Dump(floor);std::cout<<"}\n";
}
