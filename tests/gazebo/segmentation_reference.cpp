// Execute the pinned Gazebo segmentation sensor and Ogre2 label renderer.
#include <gz/sensors/SegmentationCameraSensor.hh>
#include <gz/sensors/Manager.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/SegmentationCamera.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/camera_info.pb.h>
#include <sdf/sdf.hh>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <sstream>
#include <iostream>
int main(int argc,char** argv)
{
 if(argc!=3)throw std::runtime_error("Expected mode and output file");const std::string mode=argv[1];const bool panoptic=mode.find("panoptic")!=std::string::npos;
 auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Ogre2 unavailable");auto scene=engine->CreateScene("segmentation_reference");scene->SetBackgroundColor(0,0,0,1);
 auto box=[&](const std::string& name,int label,double x,double y,double z){auto v=scene->CreateVisual(name);v->AddGeometry(scene->CreateBox());v->SetLocalScale(1,1,1);v->SetLocalPosition(x,y,z);if(label>=0)v->SetUserData("label",label);auto mat=scene->CreateMaterial();mat->SetDiffuse(.2,.4,.6);v->SetMaterial(mat);scene->RootVisual()->AddChild(v);return v;};
 auto left=box(mode=="panoptic_multilink_named"?"assembly_left":"left",10,5,1.2,0),middle=box("middle",7,5,0,0),right=box(mode=="panoptic_multilink_named"?"assembly_right":"right",10,5,-1.2,0),hidden=box("hidden",9,7,0,0);
 if(mode=="semantic_unlabeled")middle->SetUserData("label",std::string("not_an_integer"));
 if(mode=="semantic_limits"){left->SetUserData("label",0);middle->SetUserData("label",255);right->SetUserData("label",254);}
 if(mode=="semantic_near")middle->SetLocalPosition(.55,0,0);
 if(mode=="semantic_far"){left->SetLocalPosition(25,1.2,0);middle->SetLocalPosition(25,0,0);right->SetLocalPosition(25,-1.2,0);hidden->SetLocalPosition(30,0,0);}
 if(mode=="semantic_transparent")middle->Material()->SetTransparency(.5);
 if(mode=="panoptic_multilink"||mode=="panoptic_multilink_named")
 {auto model=scene->CreateVisual("assembly");scene->RootVisual()->AddChild(model);scene->RootVisual()->RemoveChild(left);scene->RootVisual()->RemoveChild(right);model->AddChild(left);model->AddChild(right);}
 std::ostringstream xml;xml<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='segmentation' type='segmentation_camera'><topic>/xovium_segmentation</topic><update_rate>30</update_rate><camera><horizontal_fov>1.0471975511965976</horizontal_fov><image><width>32</width><height>24</height><format>R8G8B8</format></image><clip><near>.1</near><far>20</far></clip><segmentation_type>"<<(panoptic?"panoptic":"semantic")<<"</segmentation_type>";
 if(mode=="semantic_intrinsics")xml<<"<lens><intrinsics><fx>40</fx><fy>35</fy><cx>13</cx><cy>10</cy><s>2</s></intrinsics></lens>";
 if(mode=="semantic_projection")xml<<"<lens><projection><p_fx>39</p_fx><p_fy>34</p_fy><p_cx>12</p_cx><p_cy>11</p_cy></projection></lens>";
 xml<<"</camera></sensor></link></model></sdf>";
 sdf::SDFPtr dom(new sdf::SDF);sdf::init(dom);if(!sdf::readString(xml.str(),dom))throw std::runtime_error("SDF parse failed");gz::sensors::Manager manager;auto* sensor=manager.CreateSensor<gz::sensors::SegmentationCameraSensor>(dom->Root()->GetElement("model")->GetElement("link")->GetElement("sensor"));if(!sensor)throw std::runtime_error("Sensor creation failed");sensor->SetScene(scene);auto camera=sensor->SegmentationCamera();camera->SetBackgroundLabel(mode=="semantic_background"?23:0);camera->SetBackgroundColor(gz::math::Color(.1,.2,.3,1));camera->EnableColoredMap(true);
 gz::transport::Node node;gz::msgs::Image labels,colors;gz::msgs::CameraInfo info;int nl=0,nc=0,ni=0;std::mutex mutex;std::condition_variable cv;
 std::function<void(const gz::msgs::Image&)> onLabels=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);labels=m;++nl;cv.notify_all();},onColors=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);colors=m;++nc;cv.notify_all();};std::function<void(const gz::msgs::CameraInfo&)> onInfo=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);info=m;++ni;cv.notify_all();};node.Subscribe("/xovium_segmentation/labels_map",onLabels);node.Subscribe("/xovium_segmentation/colored_map",onColors);node.Subscribe(sensor->InfoTopic(),onInfo);
 for(int i=0;i<1000&&!(sensor->HasConnections()&&sensor->HasInfoConnections());++i)std::this_thread::sleep_for(std::chrono::milliseconds(2));std::this_thread::sleep_for(std::chrono::milliseconds(200));
 std::ofstream out(argv[2]);out<<std::setprecision(17)<<"{\"mode\":"<<std::quoted(mode)<<",\"sdf\":"<<std::quoted(xml.str())<<",\"frames\":[";
 for(int frame=0;frame<3;++frame)
 {
  if(mode=="panoptic_remove"&&frame==1){scene->DestroyVisual(right);right.reset();}
  if(mode=="panoptic_remove"&&frame==2)right=box("right",10,5,-1.2,0);
  if(mode=="panoptic_motion")left->SetLocalPosition(5,frame==1?100:1.2,0);
  if(!sensor->Update(std::chrono::milliseconds(4000+34*frame)))throw std::runtime_error("Sensor update failed");std::unique_lock<std::mutex> lock(mutex);if(!cv.wait_for(lock,std::chrono::seconds(3),[&]{return nl>frame&&nc>frame&&ni>frame;}))throw std::runtime_error("Transport images unavailable");
  if(frame)out<<',';auto stamp=[](const auto& m){return m.header().stamp().sec()*1000000000LL+m.header().stamp().nsec();};out<<"{\"width\":"<<labels.width()<<",\"height\":"<<labels.height()<<",\"step\":"<<labels.step()<<",\"format\":"<<labels.pixel_format_type()<<",\"stamp_ns\":"<<stamp(labels)<<",\"color_stamp_ns\":"<<stamp(colors)<<",\"info_stamp_ns\":"<<stamp(info);
  auto bytes=[&](const char* name,const auto& message){out<<",\""<<name<<"\":[";for(size_t i=0;i<message.data().size();++i){if(i)out<<',';out<<int(static_cast<unsigned char>(message.data()[i]));}out<<']';};bytes("labels",labels);bytes("colors",colors);out<<",\"intrinsics\":[";for(int i=0;i<info.intrinsics().k_size();++i){if(i)out<<',';out<<info.intrinsics().k(i);}out<<"]}";
 }
 out<<"]}\n";node.Unsubscribe("/xovium_segmentation/labels_map");node.Unsubscribe("/xovium_segmentation/colored_map");node.Unsubscribe(sensor->InfoTopic());manager.Remove(sensor->Id());engine->DestroyScene(scene);gz::rendering::unloadEngine(engine->Name());
}
