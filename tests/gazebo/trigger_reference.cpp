// Exercise actual gz-sensors 10.1.1 trigger transport, scheduler and rendered RGB output.
#include <gz/sensors/CameraSensor.hh>
#include <gz/sensors/Manager.hh>
#include <gz/sensors/config.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/image.pb.h>
#include <sdf/sdf.hh>
#include <fstream>
#include <thread>
#include <stdexcept>
using namespace std::chrono_literals;
int main(int argc,char** argv)
{
 if(argc!=2)throw std::runtime_error("Expected JSON output path");
 auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Ogre2 unavailable");auto scene=engine->CreateScene("trigger_reference");
 sdf::SDFPtr dom(new sdf::SDF);sdf::init(dom);
 if(!sdf::readString("<sdf version='1.12'><model name='m'><link name='l'><sensor name='trigger' type='camera'><topic>/xovium_trigger_image</topic><update_rate>1</update_rate><camera><triggered>true</triggered><trigger_topic>/xovium_trigger_request</trigger_topic><horizontal_fov>1.2</horizontal_fov><image><width>32</width><height>24</height><format>R8G8B8</format></image><clip><near>.1</near><far>20</far></clip></camera></sensor></link></model></sdf>",dom))throw std::runtime_error("SDF parse failed");
 gz::sensors::Manager manager;auto* camera=manager.CreateSensor<gz::sensors::CameraSensor>(dom->Root()->GetElement("model")->GetElement("link")->GetElement("sensor"));if(!camera)throw std::runtime_error("Camera creation failed");camera->SetScene(scene);gz::sensors::Sensor* sensor=camera;
 int images=0;int64_t stamp=-1;std::function<void(const gz::msgs::Image&)> callback=[&](const auto& m){++images;stamp=m.header().stamp().sec()*1000000LL+m.header().stamp().nsec()/1000;if(m.data().size()!=32*24*3)throw std::runtime_error("Incomplete rendered RGB image");};auto connection=camera->ConnectImageCallback(callback);
 gz::transport::Node node;auto pub=node.Advertise<gz::msgs::Boolean>("/xovium_trigger_request");auto connect=[&](){const auto end=std::chrono::steady_clock::now()+3s;while(!pub.HasConnections()&&std::chrono::steady_clock::now()<end)std::this_thread::sleep_for(1ms);if(!pub.HasConnections())throw std::runtime_error("Trigger connection timeout");};connect();
 auto event=[&](bool value){gz::msgs::Boolean m;m.set_data(value);if(!pub.Publish(m))throw std::runtime_error("Trigger publish failed");const auto end=std::chrono::steady_clock::now()+3s;while(!sensor->HasPendingTrigger()&&std::chrono::steady_clock::now()<end)std::this_thread::sleep_for(1ms);if(!sensor->HasPendingTrigger())throw std::runtime_error("Pending trigger timeout");};
 std::ofstream out(argv[1]);out<<"{\"gz_sensors_version\":\""<<GZ_SENSORS_VERSION_FULL<<"\",\"cases\":[";bool first=true;
 auto step=[&](const char* name,int64_t time,bool force=false){time*=10;int before=images;bool updated=sensor->Update(std::chrono::microseconds(time),force);if(!first)out<<',';first=false;out<<"{\"name\":\""<<name<<"\",\"time_us\":"<<time<<",\"updated\":"<<(updated?"true":"false")<<",\"images\":"<<images-before<<",\"stamp_us\":"<<stamp<<",\"pending\":"<<(sensor->HasPendingTrigger()?"true":"false")<<"}";};
 step("no_trigger",4000);event(false);step("false_event",8000);step("no_repeated_capture",12000);event(true);step("true_event_bypasses_1hz",16000);
 // Each publish has completed before the next update; events coalesce in one Boolean flag.
 event(false);event(true);event(false);std::this_thread::sleep_for(50ms);step("burst",20000);step("burst_drained",24000);
 sensor->SetActive(false);event(false);step("inactive_forced_by_trigger",28000);step("inactive_no_trigger",32000);sensor->SetActive(true);
 event(true);sensor->SetTriggered(false);step("disable_clears_pending_continuous",36000);step("continuous_rate_gate",40000);
 sensor->SetTriggered(true,"/xovium_trigger_request");connect();step("reenabled_waits",44000);event(true);step("reenabled_trigger",48000);step("explicit_force",52000,true);
 out<<"]}\n";connection.reset();manager.Remove(sensor->Id());engine->DestroyScene(scene);
}
