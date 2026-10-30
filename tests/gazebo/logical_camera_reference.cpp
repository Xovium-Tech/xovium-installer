// Actual gz-sensors 10.1.1 logical camera: origin/frustum tests and relative poses.
#include <gz/sensors/LogicalCameraSensor.hh>
#include <gz/sensors/config.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Frustum.hh>
#include <sdf/sdf.hh>
#include <iostream>
#include <iomanip>
#include <map>
#include <vector>
#include <sstream>
#include <stdexcept>
using V=gz::math::Vector3d;using Q=gz::math::Quaterniond;using P=gz::math::Pose3d;
void Pose(const P& p){auto q=p.Rot();std::cout<<'['<<p.Pos().X()<<','<<-p.Pos().Y()<<','<<-p.Pos().Z()<<','<<q.X()<<','<<-q.Y()<<','<<-q.Z()<<','<<q.W()<<']';}
struct Scenario{std::string name;double near=.1,far=10,fov=1.2,aspect=1.5;P sensor{};};
int main()
{
 std::vector<Scenario> cases={{"grid"},{"narrow",.1,10,.3,1.5},{"wide",.1,10,2.8,1.5},{"tall",.1,10,1.2,.4},{"short",.1,10,1.2,4},{"near",2,10,1.2,1.5},{"far",.1,3,1.2,1.5},{"rotated",.1,10,1.2,1.5,P(2,-3,4,.4,-.3,.8)},{"translated",.1,10,1.2,1.5,P(10000,-20000,30000,0,0,0)},{"mount",.1,10,1.2,1.5,P(.2,.5,-.4,-.2,.7,-1.1)},{"empty"},{"collinear"},{"moving"},{"removed"},{"zero_near",0,10,1.2,1.5},{"tiny_near",1e-8,10,1.2,1.5}};
 std::cout<<std::setprecision(17)<<"{\"gz_sensors_version\":\""<<GZ_SENSORS_VERSION_FULL<<"\",\"cases\":[";bool firstCase=true;
 for(size_t c=0;c<cases.size();++c)
 {
  const auto& spec=cases[c];std::ostringstream xml;xml<<std::setprecision(17)<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='logical' type='logical_camera'><topic>/logical_reference/"<<c<<"</topic><logical_camera><near>"<<spec.near<<"</near><far>"<<spec.far<<"</far><horizontal_fov>"<<spec.fov<<"</horizontal_fov><aspect_ratio>"<<spec.aspect<<"</aspect_ratio></logical_camera></sensor></link></model></sdf>";
  sdf::SDFPtr doc(new sdf::SDF);sdf::init(doc);if(!sdf::readString(xml.str(),doc))throw std::runtime_error("SDF parse failed");gz::sensors::LogicalCameraSensor sensor;if(!sensor.Load(doc->Root()->GetElement("model")->GetElement("link")->GetElement("sensor"))||!sensor.Init())throw std::runtime_error("Logical sensor failed to initialize");sensor.SetPose(spec.sensor);
  std::map<std::string,P> models;
  auto add=[&](const std::string& name,V pos,Q rot=Q::Identity){models[name]=spec.sensor*P(pos,rot);};
  if(spec.name!="empty")
  {
   int n=0;for(double x:{-2.,0.,.05,.1,1.,3.,9.,10.,11.})for(double y:{-5.,-1.,0.,1.,5.})for(double z:{-3.,0.,3.})add("grid_"+std::to_string(n++),V(x,y,z),Q(.1*n,-.07*n,.03*n));
   // Deliberately sample immediately either side of each clipping boundary.
   for(double delta:{-1e-7,1e-7})
   {const std::string side=delta<0?"inside":"outside";add("horizontal_"+side,V(4,4*std::tan(spec.fov/2)+delta,0));add("vertical_"+side,V(4,0,4*std::tan(spec.fov/2)/spec.aspect+delta));add("near_"+side,V(spec.near+delta,0,0));add("far_"+side,V(spec.far+delta,0,0));}
  }
  if(spec.name=="collinear"){models.clear();for(int i=1;i<6;++i)add("occluded_"+std::to_string(i),V(i,0,0));}
  if(spec.name=="moving"||spec.name=="removed")
  {
   auto initial=models;sensor.SetModelPoses(std::move(initial));sensor.Update(std::chrono::microseconds(4000));models.clear();
   if(spec.name=="moving"){add("moving_into_view",V(3,.2,.3),Q(.4,-.2,.7));add("moving_outside",V(3,10,0));}
  }
  auto input=models;sensor.SetModelPoses(std::move(models));if(!sensor.Update(std::chrono::microseconds(8000)))throw std::runtime_error("Logical update failed");auto output=sensor.Image();
  if(!firstCase)std::cout<<',';firstCase=false;std::cout<<"{\"name\":\""<<spec.name<<"\",\"near\":"<<sensor.Near()<<",\"far\":"<<sensor.Far()<<",\"hfov\":"<<sensor.HorizontalFOV().Radian()<<",\"aspect\":"<<sensor.AspectRatio()<<",\"time_us\":"<<output.header().stamp().sec()*1000000LL+output.header().stamp().nsec()/1000<<",\"sensor_pose_ned\":";Pose(spec.sensor);
  const auto& reported=output.pose();std::cout<<",\"reported_sensor_pose_ned\":";Pose(P(V(reported.position().x(),reported.position().y(),reported.position().z()),Q(reported.orientation().w(),reported.orientation().x(),reported.orientation().y(),reported.orientation().z())));
  // Inspect the exact gz-math dependency used by LogicalCameraSensor. This
  // preserves numerical evidence for degenerate / almost-degenerate planes.
  gz::math::Frustum frustum(spec.near,spec.far,spec.fov,spec.aspect,spec.sensor);
  std::cout<<",\"source_planes_ned\":[";
  for(int i=0;i<6;++i){auto p=frustum.Plane(static_cast<gz::math::Frustum::FrustumPlane>(i));if(i)std::cout<<',';std::cout<<'['<<p.Normal().X()<<','<<-p.Normal().Y()<<','<<-p.Normal().Z()<<','<<p.Offset()<<']';}
  std::cout<<"],\"models\":[";bool first=true;for(const auto& m:input){if(!first)std::cout<<',';first=false;std::cout<<"{\"id\":\""<<m.first<<"\",\"pose_ned\":";Pose(m.second);std::cout<<'}';}
  std::cout<<"],\"detections\":[";first=true;for(const auto& m:output.model()){if(!first)std::cout<<',';first=false;const auto& p=m.pose();P pose(V(p.position().x(),p.position().y(),p.position().z()),Q(p.orientation().w(),p.orientation().x(),p.orientation().y(),p.orientation().z()));std::cout<<"{\"id\":\""<<m.name()<<"\",\"pose_frd\":";Pose(pose);std::cout<<'}';}std::cout<<"]}";
 }
 std::cout<<"]}\n";
}
