// Execute the pinned upstream implementation directly, unchanged, on organized
// point clouds. This tests the actual system algorithm, not a copied equation.
#include "OpticalTactilePlugin.cc"
#include <gz/msgs/image.pb.h>
#include <iostream>
#include <iomanip>
#include <condition_variable>
#include <chrono>
#include <cstring>
#include <limits>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/DepthCamera.hh>
#include <gz/rendering/Material.hh>
int main(int argc,char** argv)
{
 const std::string mode=argc>1?argv[1]:"flat";const bool rendered=mode.find("rendered_")==0;const int width=rendered?32:9,height=rendered?32:7,stride=mode=="sparse"?3:1;
 gz::sim::systems::OpticalTactilePluginPrivate sensor;sensor.initialized=true;sensor.sensorSize={.5,.2,.2};sensor.depthCameraOffset.Pos().X(-.02);sensor.extendedSensing=.001;sensor.visualizationResolution=stride;
 gz::msgs::PointCloudPacked cloud;cloud.set_width(width);cloud.set_height(height);cloud.set_point_step(12);cloud.set_row_step(width*12);cloud.set_is_bigendian(false);cloud.set_is_dense(false);
 for(int i=0;i<3;++i){auto* f=cloud.add_field();f->set_name(i==0?"x":i==1?"y":"z");f->set_offset(i*4);f->set_datatype(gz::msgs::PointCloudPacked::Field::FLOAT32);f->set_count(1);}
 std::vector<float> points(width*height*3);
 for(int y=0;y<height;++y)for(int x=0;x<width;++x)
 {
  float right=(x-4)*.01f,down=(y-3)*.01f,depth=.1f;
  if(mode=="tilted")depth+=.2f*right-.3f*down;
  if(mode=="curved")depth+=4*right*right+2*down*down;
  if(mode=="outside")depth=1;
  if(mode=="edge"&&x>=5)depth=1;
  if(mode=="hole"&&x==4&&y==3)depth=std::numeric_limits<float>::infinity();
  int i=(y*width+x)*3;points[i]=depth;points[i+1]=-right;points[i+2]=-down;
 }
 if(rendered)
 {
  sensor.sensorSize={1,20,20};sensor.depthCameraOffset.Pos().X(mode=="rendered_moved"?-3:-4);
  auto* engine=gz::rendering::engine("ogre2",{{"headless","1"}});if(!engine)throw std::runtime_error("Ogre2 unavailable");auto scene=engine->CreateScene("tactile_reference");auto root=scene->RootVisual();
  if(mode!="rendered_empty")
  {
   auto wall=scene->CreateVisual();wall->AddGeometry(scene->CreateBox());wall->SetLocalScale(1,10,10);wall->SetLocalPosition(mode=="rendered_rotated"?gz::math::Vector3d(0,-5,0):gz::math::Vector3d(5,0,0));wall->SetLocalRotation(0,0,mode=="rendered_tilted"?-GZ_PI/9:mode=="rendered_rotated"?-GZ_PI/2:0);root->AddChild(wall);
  }
  auto camera=scene->CreateDepthCamera("tactile_depth");camera->SetImageWidth(width);camera->SetImageHeight(height);camera->SetNearClipPlane(.01);camera->SetFarClipPlane(20);camera->SetAspectRatio(1);camera->SetHFOV(GZ_PI/3);camera->SetLocalPosition(mode=="rendered_moved"?1:0,0,0);camera->SetLocalRotation(0,0,mode=="rendered_rotated"?-GZ_PI/2:0);camera->CreateDepthTexture();root->AddChild(camera);bool captured=false;
  auto connection=camera->ConnectNewRgbPointCloud([&](const float* data,unsigned int w,unsigned int h,unsigned int channels,const std::string&){if(w!=width||h!=height||channels!=4)throw std::runtime_error("Unexpected point cloud layout");for(int i=0;i<width*height;++i)for(int axis=0;axis<3;++axis)points[3*i+axis]=data[4*i+axis];captured=true;});camera->Update();if(!captured)throw std::runtime_error("Depth frame missing");connection.reset();root->RemoveChild(camera);scene->DestroySensor(camera);camera.reset();engine->DestroyScene(scene);gz::rendering::unloadEngine(engine->Name());
 }
 cloud.set_data(points.data(),points.size()*sizeof(float));sensor.cameraMsg=cloud;
 gz::transport::Node node;std::mutex mutex;std::condition_variable cv;gz::msgs::Image received;bool done=false;
 std::function<void(const gz::msgs::Image&)> cb=[&](const auto& m){std::lock_guard<std::mutex> l(mutex);received=m;done=true;cv.notify_all();};
 node.Subscribe("/xovium_tactile/reference",cb);sensor.normalForcesPub=node.Advertise<gz::msgs::Image>("/xovium_tactile/reference");sensor.ComputeNormalForces(cloud,false);
 {std::unique_lock<std::mutex> l(mutex);if(!cv.wait_for(l,std::chrono::seconds(5),[&]{return done;}))return 2;}
 std::cout<<std::setprecision(10)<<"{\"mode\":"<<std::quoted(mode)<<",\"width\":"<<width<<",\"height\":"<<height<<",\"stride\":"<<stride<<",\"step\":"<<received.step()<<",\"pixel_format\":"<<received.pixel_format_type()<<",\"has_stamp\":"<<(received.has_header()&&received.header().has_stamp()?"true":"false")<<",\"points_flu\":[";
 auto num=[](float v){if(std::isfinite(v))std::cout<<v;else std::cout<<"null";};
 for(size_t i=0;i<points.size();++i){if(i)std::cout<<',';num(points[i]);}std::cout<<"],\"normals_flu\":[";
 for(size_t i=0;i<received.data().size()/sizeof(float);++i){float v;std::memcpy(&v,received.data().data()+i*sizeof(float),sizeof(v));if(i)std::cout<<',';num(v);}std::cout<<"]}\n";
}
