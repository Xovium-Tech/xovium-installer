// Execute actual pinned Gazebo RGBD / depth point-cloud publishers through Ogre2.
#include <gz/sensors/RgbdCameraSensor.hh>
#include <gz/sensors/DepthCameraSensor.hh>
#include <gz/sensors/Manager.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Material.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/camera_info.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <sdf/sdf.hh>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <mutex>
#include <condition_variable>
#include <thread>
#include <cmath>
#include <cstring>
int main(int argc,char** argv)
{
 if(argc!=3)throw std::runtime_error("Expected mode and output file");const std::string mode=argv[1];const bool rgbd=mode.find("rgbd")==0,onlyPoints=mode.find("only_points")!=std::string::npos;
 const int width=16,height=12;const double mean=mode.find("positive")!=std::string::npos?.2:mode.find("negative")!=std::string::npos?-.2:0,stddev=mode.find("noise")!=std::string::npos?.1:0;
 const bool custom=mode.find("intrinsics")!=std::string::npos,projection=mode.find("projection")!=std::string::npos;
 auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Ogre2 unavailable");auto scene=engine->CreateScene("rgbd_reference");scene->SetBackgroundColor(0,0,0,1);scene->SetAmbientLight(1,1,1);
 if(mode!="rgbd_empty")
 {
  auto box=scene->CreateVisual();box->AddGeometry(scene->CreateBox());box->SetLocalScale(1,100,100);box->SetLocalPosition(mode=="rgbd_far"?30:mode=="rgbd_far_edge"?20:mode=="rgbd_near"?.55:mode=="rgbd_negative_clip"?.65:5,0,0);if(mode=="rgbd_tilted")box->SetLocalRotation(0,0,.2);
  auto material=scene->CreateMaterial();material->SetAmbient(0,0,0);material->SetDiffuse(0,0,0);material->SetEmissive(.2,.4,.6);box->SetMaterial(material);scene->RootVisual()->AddChild(box);
 }
 std::ostringstream xml;xml<<"<sdf version='1.12'><model name='m'><link name='l'><sensor name='rgbd' type='"<<(rgbd?"rgbd_camera":"depth_camera")<<"'><topic>/xovium_rgbd</topic><update_rate>30</update_rate>";
 if(mode=="rgbd_moved")xml<<"<pose>1 .1 .2 0 0 0</pose>";if(mode=="rgbd_rotated")xml<<"<pose>0 0 0 0 0 .2</pose>";
 xml<<"<camera><horizontal_fov>1.0471975511965976</horizontal_fov><image><width>16</width><height>12</height><format>"<<(mode=="rgbd_mono_ignored"?"L8":"R8G8B8")<<"</format></image><clip><near>.1</near><far>20</far></clip><optical_frame_id>test_optical</optical_frame_id>";
 if(custom)xml<<"<lens><intrinsics><fx>20</fx><fy>17</fy><cx>6</cx><cy>5</cy><s>1</s></intrinsics></lens>";
 if(projection)xml<<"<lens><projection><p_fx>19</p_fx><p_fy>18</p_fy><p_cx>7</p_cx><p_cy>5.5</p_cy><tx>-2</tx><ty>1</ty></projection></lens>";
 if(mode.find("depth_near")!=std::string::npos)xml<<"<depth_camera><clip><near>5</near></clip></depth_camera>";
 if(mode.find("depth_far")!=std::string::npos)xml<<"<depth_camera><clip><far>4</far></clip></depth_camera>";
 xml<<"<noise><type>gaussian</type><mean>"<<mean<<"</mean><stddev>"<<stddev<<"</stddev></noise></camera></sensor></link></model></sdf>";
 sdf::SDFPtr dom(new sdf::SDF);sdf::init(dom);if(!sdf::readString(xml.str(),dom))throw std::runtime_error("SDF parse failed");auto element=dom->Root()->GetElement("model")->GetElement("link")->GetElement("sensor");gz::sensors::Manager manager;
 gz::sensors::CameraSensor* sensor=rgbd?static_cast<gz::sensors::CameraSensor*>(manager.CreateSensor<gz::sensors::RgbdCameraSensor>(element)):manager.CreateSensor<gz::sensors::DepthCameraSensor>(element);if(!sensor)throw std::runtime_error("Sensor load failed");sensor->SetScene(scene);
 gz::transport::Node node;gz::msgs::Image color,depth;gz::msgs::PointCloudPacked points;gz::msgs::CameraInfo info;int colors=0,depths=0,clouds=0,infos=0;std::mutex mutex;std::condition_variable cv;
 std::function<void(const gz::msgs::Image&)> onColor=[&](const auto& m){std::lock_guard<std::mutex> lock(mutex);color=m;++colors;cv.notify_all();},onDepth=[&](const auto& m){std::lock_guard<std::mutex> lock(mutex);depth=m;++depths;cv.notify_all();};std::function<void(const gz::msgs::PointCloudPacked&)> onPoints=[&](const auto& m){std::lock_guard<std::mutex> lock(mutex);points=m;++clouds;cv.notify_all();};std::function<void(const gz::msgs::CameraInfo&)> onInfo=[&](const auto& m){std::lock_guard<std::mutex> lock(mutex);info=m;++infos;cv.notify_all();};
 if(rgbd)node.Subscribe("/xovium_rgbd/image",onColor);if(!onlyPoints)node.Subscribe(rgbd?"/xovium_rgbd/depth_image":"/xovium_rgbd",onDepth);node.Subscribe("/xovium_rgbd/points",onPoints);node.Subscribe(sensor->InfoTopic(),onInfo);
 auto connected=[&]{if(rgbd){auto* s=static_cast<gz::sensors::RgbdCameraSensor*>(sensor);return s->HasColorConnections()&&s->HasPointConnections()&&(onlyPoints||s->HasDepthConnections())&&s->HasInfoConnections();}auto* s=static_cast<gz::sensors::DepthCameraSensor*>(sensor);return s->HasPointConnections()&&(onlyPoints||s->HasDepthConnections())&&s->HasInfoConnections();};
 for(int i=0;i<1000&&!connected();++i)std::this_thread::sleep_for(std::chrono::milliseconds(2));if(!connected())throw std::runtime_error("Transport subscribers unavailable");
 auto update=[&](int frame){if(!sensor->Update(std::chrono::milliseconds(4000+frame*34)))throw std::runtime_error("Update failed");std::unique_lock<std::mutex> lock(mutex);if(!cv.wait_for(lock,std::chrono::seconds(3),[&]{return clouds>frame&&infos>frame&&(!rgbd||colors>frame)&&(onlyPoints||depths>frame);}))throw std::runtime_error("Synchronized transport publications missing");};update(0);
 std::ofstream out(argv[2]);out<<std::setprecision(17)<<"{\"mode\":"<<std::quoted(mode)<<",\"width\":16,\"height\":12,\"mean\":"<<mean<<",\"stddev\":"<<stddev<<",\"sdf\":"<<std::quoted(xml.str())<<",\"point_step\":"<<points.point_step()<<",\"row_step\":"<<points.row_step()<<",\"dense\":"<<(points.is_dense()?"true":"false");
 auto value=[&](float v){if(std::isfinite(v))out<<v;else out<<std::quoted(std::isnan(v)?"nan":v<0?"-inf":"inf");};auto stamp=[](const auto& m){return m.header().stamp().sec()*1000000000LL+m.header().stamp().nsec();};out<<",\"stamps_ns\":["<<stamp(color)<<','<<stamp(depth)<<','<<stamp(points)<<','<<stamp(info)<<']';
 int xo=-1,yo=-1,zo=-1,co=-1;out<<",\"fields\":[";for(int i=0;i<points.field_size();++i){auto f=points.field(i);if(i)out<<',';out<<"{\"name\":"<<std::quoted(f.name())<<",\"offset\":"<<f.offset()<<",\"datatype\":"<<f.datatype()<<'}';if(f.name()=="x")xo=f.offset();if(f.name()=="y")yo=f.offset();if(f.name()=="z")zo=f.offset();if(f.name()=="rgb")co=f.offset();}out<<']';if(xo<0||yo<0||zo<0||co<0)throw std::runtime_error("Point fields missing");
 auto scalar=[&](int i,int offset){float v;std::memcpy(&v,points.data().data()+i*points.point_step()+offset,4);return v;};out<<",\"points_flu_rgb\":[";for(int i=0;i<width*height;++i){if(i)out<<',';out<<'[';value(scalar(i,xo));out<<',';value(scalar(i,yo));out<<',';value(scalar(i,zo));const auto* p=reinterpret_cast<const unsigned char*>(points.data().data()+i*points.point_step()+co);out<<','<<int(p[2])<<','<<int(p[1])<<','<<int(p[0])<<']';}out<<']';
 out<<",\"depth\":[";for(int i=0;i<depth.data().size()/4;++i){if(i)out<<',';float v;std::memcpy(&v,depth.data().data()+i*4,4);value(v);}out<<"],\"color\":[";for(size_t i=0;i<color.data().size();++i){if(i)out<<',';out<<int(static_cast<unsigned char>(color.data()[i]));}out<<']';
 auto arr=[&](const char* name,const auto& data){out<<",\""<<name<<"\":[";for(int i=0;i<data.size();++i){if(i)out<<',';out<<data[i];}out<<']';};arr("intrinsics",info.intrinsics().k());arr("projection",info.projection().p());
 if(stddev>0){double sum=0,sq=0,rgbSum=0,rgbSq=0,yx=0,zx=0,yy=0,zz=0;int64_t n=0;for(int f=1;f<=1000;++f){update(f);for(int y=0;y<height;++y)for(int x=0;x<width;++x){const int i=y*width+x;const double dx=scalar(i,xo)-4.5,dy=scalar(i,yo)+4.5*(x+.5-width/2.)/(width/(2*std::tan(M_PI/6))),dz=scalar(i,zo)+4.5*(y+.5-height/2.)/(width/(2*std::tan(M_PI/6)));const auto* p=reinterpret_cast<const unsigned char*>(points.data().data()+i*points.point_step()+co);double r=p[2]/255.;sum+=dx;sq+=dx*dx;yx+=dx*dy;zx+=dx*dz;yy+=dy*dy;zz+=dz*dz;rgbSum+=r;rgbSq+=r*r;++n;}}
 out<<",\"noise_stats\":{\"count\":"<<n<<",\"mean\":"<<sum/n<<",\"variance\":"<<sq/n-std::pow(sum/n,2)<<",\"xy_moment\":"<<yx/n<<",\"xz_moment\":"<<zx/n<<",\"y_square\":"<<yy/n<<",\"z_square\":"<<zz/n<<",\"rgb_mean\":"<<rgbSum/n<<",\"rgb_variance\":"<<rgbSq/n-std::pow(rgbSum/n,2)<<'}';}
 out<<"}\n";node.Unsubscribe("/xovium_rgbd/image");node.Unsubscribe("/xovium_rgbd/depth_image");node.Unsubscribe("/xovium_rgbd");node.Unsubscribe("/xovium_rgbd/points");node.Unsubscribe(sensor->InfoTopic());manager.Remove(sensor->Id());engine->DestroyScene(scene);gz::rendering::unloadEngine(engine->Name());
}
