// Execute ImuSensor from pinned gz-sensors 10.1.1, including its actual message covariance.
#include <gz/sensors/ImuSensor.hh>
#include <gz/sensors/config.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/imu.pb.h>
#include <sdf/Imu.hh>
#include <sdf/Sensor.hh>
#include <sdf/Noise.hh>
#include <iostream>
#include <iomanip>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <stdexcept>
using V=gz::math::Vector3d;using Q=gz::math::Quaterniond;
void Vector(const V& v){std::cout<<'['<<v.X()<<','<<v.Y()<<','<<v.Z()<<']';}
void Quat(const Q& q){std::cout<<'['<<q.X()<<','<<q.Y()<<','<<q.Z()<<','<<q.W()<<']';}
struct Physics { V acceleration{},rates{},alpha{},mount{},mountRpy{},bodyRpy{},com{}; };
int main()
{
  const Physics cases[]={ {}, {{0,0,9.80665}}, {{2,-3,4}}, {{2,-3,4},{.1,.2,-.4},{},{},{.3,.2,-.5},{-.4,.2,.8}}, {{},{0,0,3},{},{2,0,0}}, {{1,2,3},{.2,-.3,.4},{1,2,3},{0,-1,.5},{.2,-.4,.6},{-.3,.2,1.2},{.3,.4,.2}} };
  std::cout<<std::setprecision(17)<<"{\"gz_sensors_version\":\""<<GZ_SENSORS_VERSION_FULL<<"\",\"scenarios\":[";bool first=true;int index=0;
  for(int reference=0;reference<5;++reference)for(int scenario=0;scenario<8;++scenario)
  {
    const auto p=cases[scenario<6?scenario:0];const bool enabled=scenario!=6;const bool covariance=scenario==7;
    const char* names[]={"NED","ENU","NWU","NONE","CUSTOM"};const V initialRpy(.2,-.3,.4),customRpy(.7,-.3,.5),gravity(0,0,9.80665);
    sdf::Imu spec;spec.SetLocalization(names[reference]);spec.SetCustomRpy(customRpy);spec.SetCustomRpyParentFrame("world");
    if(covariance)
    {
      sdf::Noise n;n.SetType(sdf::NoiseType::GAUSSIAN);n.SetStdDev(.02);spec.SetLinearAccelerationXNoise(n);n.SetStdDev(.03);spec.SetLinearAccelerationYNoise(n);n.SetStdDev(.04);spec.SetLinearAccelerationZNoise(n);
      n.SetStdDev(.001);spec.SetAngularVelocityXNoise(n);n.SetStdDev(.002);spec.SetAngularVelocityYNoise(n);n.SetStdDev(.003);spec.SetAngularVelocityZNoise(n);
    }
    sdf::Sensor config;config.SetName("imu_reference");config.SetType(sdf::SensorType::IMU);config.SetImuSensor(spec);
    const std::string topic="/xovium_reference/imu/"+std::to_string(index++);config.SetTopic(topic);
    gz::sensors::ImuSensor sensor;if(!sensor.Load(config)||!sensor.Init())throw std::runtime_error("IMU load failed");
    std::mutex mutex;std::condition_variable ready;bool received=false;gz::msgs::IMU output;
    gz::transport::Node node;std::function<void(const gz::msgs::IMU&)> callback=[&](const auto& m){std::lock_guard<std::mutex> lock(mutex);output=m;received=true;ready.notify_one();};
    if(!node.Subscribe(topic,callback))throw std::runtime_error("IMU subscription failed");
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(!sensor.HasConnections()&&std::chrono::steady_clock::now()<deadline)std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if(!sensor.HasConnections())throw std::runtime_error("IMU connection timeout");
    const Q mount(p.mountRpy.X(),-p.mountRpy.Y(),-p.mountRpy.Z()),body(p.bodyRpy),orientation=body*mount;
    const V lever=body.RotateVector({p.mount.X(),-p.mount.Y(),-p.mount.Z()})-p.com;
    const V acceleration=p.acceleration+p.alpha.Cross(lever)+p.rates.Cross(p.rates.Cross(lever));
    sensor.SetOrientationReference(Q(initialRpy)*mount);sensor.SetWorldFrameOrientation(Q::Identity,gz::sensors::WorldFrameEnumType::NED);sensor.SetOrientationEnabled(enabled);
    sensor.SetWorldPose({V::Zero,orientation});sensor.SetGravity(gravity);sensor.SetLinearAcceleration(orientation.Inverse().RotateVector(acceleration));sensor.SetAngularVelocity(orientation.Inverse().RotateVector(p.rates));
    if(!sensor.Update(std::chrono::microseconds(4000)))throw std::runtime_error("IMU update failed");
    {std::unique_lock<std::mutex> lock(mutex);if(!ready.wait_for(lock,std::chrono::seconds(3),[&]{return received;}))throw std::runtime_error("IMU message timeout");}
    if(!first)std::cout<<',';first=false;std::cout<<"{\"reference\":"<<reference<<",\"case\":"<<scenario<<",\"acceleration\":";Vector(p.acceleration);std::cout<<",\"rates\":";Vector(p.rates);std::cout<<",\"alpha\":";Vector(p.alpha);
    std::cout<<",\"mount\":";Vector(p.mount);std::cout<<",\"mount_rpy\":";Vector(p.mountRpy);std::cout<<",\"body_rpy\":";Vector(p.bodyRpy);std::cout<<",\"com\":";Vector(p.com);std::cout<<",\"initial_rpy\":";Vector(initialRpy);std::cout<<",\"custom_rpy\":";Vector(customRpy);
    std::cout<<",\"specific_force\":";Vector(sensor.LinearAcceleration());std::cout<<",\"angular_velocity\":";Vector(sensor.AngularVelocity());std::cout<<",\"orientation\":";Quat(sensor.Orientation());std::cout<<",\"orientation_reference\":";Quat(sensor.OrientationReference());
    std::cout<<",\"has_orientation\":"<<(output.has_orientation()?"true":"false")<<",\"accel_variance\":["<<output.linear_acceleration_covariance().data(0)<<','<<output.linear_acceleration_covariance().data(4)<<','<<output.linear_acceleration_covariance().data(8)<<"],\"gyro_variance\":["<<output.angular_velocity_covariance().data(0)<<','<<output.angular_velocity_covariance().data(4)<<','<<output.angular_velocity_covariance().data(8)<<"]}";
    node.Unsubscribe(topic);
  }
  std::cout<<"]}\n";
}
