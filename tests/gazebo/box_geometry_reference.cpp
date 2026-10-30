// Actual bounding-box transport for equivalent compound / baked-bone geometry.
#include <gz/sensors/BoundingBoxCameraSensor.hh>
#include <gz/sensors/Manager.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/BoundingBoxCamera.hh>
#include <gz/rendering/MeshDescriptor.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/SubMesh.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/annotated_axis_aligned_2d_box_v.pb.h>
#include <gz/msgs/annotated_oriented_3d_box_v.pb.h>
#include <gz/msgs/camera_info.pb.h>
#include <sdf/sdf.hh>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <sstream>
#include <iostream>
struct Object{std::string name,group,shape;int label;gz::rendering::VisualPtr visual;};
int main(int argc,char** argv)
{
 if(argc!=4)throw std::runtime_error("Expected box type, scene and output file");const std::string type=argv[1],mode=argv[2];
 auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Ogre2 unavailable");auto scene=engine->CreateScene("bounding_box_reference");scene->SetBackgroundColor(0,0,0,1);std::vector<Object> objects;
 auto add=[&](std::string name,int label,gz::math::Vector3d p,gz::math::Vector3d scale=gz::math::Vector3d::One,std::string shape="box"){
  auto v=scene->CreateVisual(name);v->AddGeometry(shape=="sphere"?scene->CreateSphere():scene->CreateBox());v->SetLocalScale(scale);v->SetLocalPosition(p);if(label>=0)v->SetUserData("label",label);auto m=scene->CreateMaterial();m->SetDiffuse(0,0,0);m->SetAmbient(0,0,0);m->SetEmissive(.2,.4,.6);v->SetMaterial(m);scene->RootVisual()->AddChild(v);objects.push_back({name,name,shape,label,v});return v;};
 using Pose=gz::math::Pose3d;using Vec=gz::math::Vector3d;
 std::vector<std::pair<Pose,Vec>> instances={{{0,-1,0,0,0,0},Vec::One},{{0,1,0,0,0,0},Vec::One}};
 if(mode=="instances_rotated")instances={{{0,-1,0,.2,-.3,.5},Vec::One},{{.2,1,.2,-.1,.4,-.3},Vec::One}};
 if(mode=="instances_scaled")instances={{{0,-1,0,0,0,0},{.4,1.1,.8}},{{.2,1,.2,0,0,0},{1.2,.7,.5}}};
 if(mode=="bone_shift")instances={{{0,1,0,0,0,0},Vec::One}};
 const auto* unit=gz::common::MeshManager::Instance()->MeshByName("unit_box");if(!unit)throw std::runtime_error("unit_box unavailable");auto source=unit->SubMeshByIndex(0).lock();
 gz::common::Mesh compound;compound.SetName("xovium_compound");gz::common::SubMesh part;
 for(const auto& [pose,scale]:instances)
 {
  const auto base=part.VertexCount();
  for(unsigned i=0;i<source->VertexCount();++i){part.AddVertex(pose.Pos()+pose.Rot().RotateVector(source->Vertex(i)*scale));part.AddNormal(pose.Rot().RotateVector(source->Normal(i)));part.AddTexCoord(source->TexCoord(i));}
  for(unsigned i=0;i<source->IndexCount();++i)part.AddIndex(base+source->Index(i));
 }
 compound.AddSubMesh(part);gz::rendering::MeshDescriptor descriptor;descriptor.meshName=compound.Name();descriptor.mesh=&compound;
 auto visual=scene->CreateVisual("compound");visual->AddGeometry(scene->CreateMesh(descriptor));visual->SetLocalPosition(4,0,0);visual->SetUserData("label",42);auto material=scene->CreateMaterial();material->SetDiffuse(0,0,0);material->SetAmbient(0,0,0);material->SetEmissive(.2,.4,.6);visual->SetMaterial(material);scene->RootVisual()->AddChild(visual);objects.push_back({"compound","compound","compound",42,visual});
 if(mode=="component_rotated")visual->SetLocalRotation(.2,-.1,.25);
 if(mode=="instances_occlusion")add("occluder",255,{2,.5,0},{1,.6,1});
 const gz::math::Pose3d cameraPose=mode=="pose"?gz::math::Pose3d(.2,-.1,.15,.05,-.08,.12):gz::math::Pose3d::Zero;
 std::ostringstream xml;xml<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='boxes' type='boundingbox_camera'><pose>"<<cameraPose<<"</pose><topic>/xovium_boxes</topic><update_rate>30</update_rate><camera><horizontal_fov>1.0471975511965976</horizontal_fov><image><width>64</width><height>48</height><format>R8G8B8</format></image><clip><near>.1</near><far>20</far></clip><box_type>"<<type<<"</box_type>";
 if(mode=="intrinsics")xml<<"<lens><intrinsics><fx>70</fx><fy>65</fy><cx>28</cx><cy>20</cy><s>2</s></intrinsics></lens>";
 if(mode=="projection")xml<<"<lens><projection><p_fx>68</p_fx><p_fy>62</p_fy><p_cx>29</p_cx><p_cy>21</p_cy></projection></lens>";
 xml<<"</camera></sensor></link></model></sdf>";
 sdf::SDFPtr dom(new sdf::SDF);sdf::init(dom);if(!sdf::readString(xml.str(),dom))throw std::runtime_error("SDF parse failed");gz::sensors::Manager manager;auto* sensor=manager.CreateSensor<gz::sensors::BoundingBoxCameraSensor>(dom->Root()->GetElement("model")->GetElement("link")->GetElement("sensor"));if(!sensor)throw std::runtime_error("Sensor creation failed");sensor->SetScene(scene);
 gz::transport::Node node;gz::msgs::AnnotatedAxisAligned2DBox_V boxes2d;gz::msgs::AnnotatedOriented3DBox_V boxes3d;gz::msgs::Image image;gz::msgs::CameraInfo info;int nb=0,ni=0,nk=0;std::mutex mutex;std::condition_variable cv;
 std::function<void(const gz::msgs::AnnotatedAxisAligned2DBox_V&)> two=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);boxes2d=m;++nb;cv.notify_all();};std::function<void(const gz::msgs::AnnotatedOriented3DBox_V&)> three=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);boxes3d=m;++nb;cv.notify_all();};std::function<void(const gz::msgs::Image&)> rgb=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);image=m;++ni;cv.notify_all();};std::function<void(const gz::msgs::CameraInfo&)> calibration=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);info=m;++nk;cv.notify_all();};
 if(type=="3d")node.Subscribe("/xovium_boxes",three);else node.Subscribe("/xovium_boxes",two);node.Subscribe("/xovium_boxes_image",rgb);node.Subscribe(sensor->InfoTopic(),calibration);
 for(int i=0;i<1000&&!(sensor->HasConnections()&&sensor->HasInfoConnections());++i)std::this_thread::sleep_for(std::chrono::milliseconds(2));std::this_thread::sleep_for(std::chrono::milliseconds(200));
 std::ofstream out(argv[3]);out<<std::setprecision(17)<<"{\"type\":"<<std::quoted(type)<<",\"mode\":"<<std::quoted(mode)<<",\"sdf\":"<<std::quoted(xml.str())<<",\"camera_pose_flu\":["<<cameraPose.X()<<','<<cameraPose.Y()<<','<<cameraPose.Z()<<','<<cameraPose.Roll()<<','<<cameraPose.Pitch()<<','<<cameraPose.Yaw()<<"],\"frames\":[";
 for(int frame=0;frame<3;++frame)
 {
  if(!sensor->Update(std::chrono::milliseconds(4000+34*frame)))throw std::runtime_error("Sensor update failed");std::unique_lock<std::mutex> lock(mutex);if(!cv.wait_for(lock,std::chrono::seconds(3),[&]{return nb>frame&&ni>frame&&nk>frame;}))throw std::runtime_error("Transport outputs unavailable");
  auto stamp=[](const auto& m){return m.header().stamp().sec()*1000000000LL+m.header().stamp().nsec();};if(frame)out<<',';out<<"{\"stamp_ns\":"<<(type=="3d"?stamp(boxes3d):stamp(boxes2d))<<",\"image_stamp_ns\":"<<stamp(image)<<",\"info_stamp_ns\":"<<stamp(info)<<",\"width\":"<<image.width()<<",\"height\":"<<image.height()<<",\"step\":"<<image.step()<<",\"boxes\":[";
  if(type=="3d")for(int i=0;i<boxes3d.annotated_box_size();++i){if(i)out<<',';const auto& a=boxes3d.annotated_box(i);const auto& b=a.box();out<<"{\"label\":"<<a.label()<<",\"center_ogre\":["<<b.center().x()<<','<<b.center().y()<<','<<b.center().z()<<"],\"size\":["<<b.boxsize().x()<<','<<b.boxsize().y()<<','<<b.boxsize().z()<<"],\"quaternion_wxyz\":["<<b.orientation().w()<<','<<b.orientation().x()<<','<<b.orientation().y()<<','<<b.orientation().z()<<"]}";}
  else for(int i=0;i<boxes2d.annotated_box_size();++i){if(i)out<<',';const auto& a=boxes2d.annotated_box(i);const auto& b=a.box();out<<"{\"label\":"<<a.label()<<",\"min\":["<<b.min_corner().x()<<','<<b.min_corner().y()<<"],\"max\":["<<b.max_corner().x()<<','<<b.max_corner().y()<<"]}";}
  out<<"],\"rgb\":[";for(size_t i=0;i<image.data().size();++i){if(i)out<<',';out<<int(static_cast<unsigned char>(image.data()[i]));}out<<"],\"intrinsics\":[";for(int i=0;i<info.intrinsics().k_size();++i){if(i)out<<',';out<<info.intrinsics().k(i);}out<<"],\"objects\":[";
  for(size_t i=0;i<objects.size();++i){if(i)out<<',';const auto& o=objects[i];const auto p=o.visual->WorldPose();const auto s=o.visual->WorldScale();out<<"{\"key\":"<<std::quoted(o.name)<<",\"group\":"<<std::quoted(o.group)<<",\"shape\":"<<std::quoted(o.shape)<<",\"label\":"<<o.label<<",\"transparency\":"<<o.visual->Material()->Transparency()<<",\"pose_flu\":["<<p.X()<<','<<p.Y()<<','<<p.Z()<<','<<p.Roll()<<','<<p.Pitch()<<','<<p.Yaw()<<"],\"scale\":["<<s.X()<<','<<s.Y()<<','<<s.Z()<<"]}";}
  out<<"]}";
 }
 out<<"],\"instances\":[";for(size_t i=0;i<instances.size();++i){if(i)out<<',';const auto& p=instances[i].first;const auto& s=instances[i].second;out<<"{\"pose_flu\":["<<p.X()<<','<<p.Y()<<','<<p.Z()<<','<<p.Roll()<<','<<p.Pitch()<<','<<p.Yaw()<<"],\"scale\":["<<s.X()<<','<<s.Y()<<','<<s.Z()<<"]}";}out<<"]}\n";node.Unsubscribe("/xovium_boxes");node.Unsubscribe("/xovium_boxes_image");node.Unsubscribe(sensor->InfoTopic());manager.Remove(sensor->Id());engine->DestroyScene(scene);gz::rendering::unloadEngine(engine->Name());
}
