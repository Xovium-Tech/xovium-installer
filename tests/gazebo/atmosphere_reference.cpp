// Execute pinned Gazebo sensor implementations and collect their real transport messages.
#include <gz/sensors/AirPressureSensor.hh>
#include <gz/sensors/AirSpeedSensor.hh>
#include <gz/sensors/config.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/air_speed.pb.h>
#include <gz/math/Rand.hh>
#include <sdf/AirPressure.hh>
#include <sdf/AirSpeed.hh>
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
template<class Message> class Inbox
{
  gz::transport::Node node;std::mutex mutex;std::condition_variable ready;Message output;bool received=false;std::string topic;
 public:
  explicit Inbox(const std::string& t):topic(t)
  {
    std::function<void(const Message&)> callback=[this](const auto& m){std::lock_guard<std::mutex> lock(mutex);output=m;received=true;ready.notify_one();};
    if(!node.Subscribe(topic,callback))throw std::runtime_error("Subscription failed");
  }
  ~Inbox(){node.Unsubscribe(topic);}
  template<class Sensor> Message Sample(Sensor& sensor,int64_t timeUs=4000)
  {
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while(!sensor.HasConnections()&&std::chrono::steady_clock::now()<deadline)std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if(!sensor.HasConnections())throw std::runtime_error("Connection timeout");
    {std::lock_guard<std::mutex> lock(mutex);received=false;}
    if(!sensor.Update(std::chrono::microseconds(timeUs)))throw std::runtime_error("Update failed");
    std::unique_lock<std::mutex> lock(mutex);if(!ready.wait_for(lock,std::chrono::seconds(5),[&]{return received;}))throw std::runtime_error("Message timeout");return output;
  }
};
sdf::Noise Noise(double mean,double stddev=0,double precision=0)
{
  sdf::Noise n;n.SetType(sdf::NoiseType::GAUSSIAN);n.SetMean(mean);n.SetStdDev(stddev);n.SetPrecision(precision);
  n.SetDynamicBiasStdDev(5);n.SetDynamicBiasCorrelationTime(.1);return n;
}
struct Moments
{
  int n=0;double sum=0,squares=0;
  void Add(double v){++n;sum+=v;squares+=v*v;}
  void Print(){std::cout<<"{\"samples\":"<<n<<",\"mean\":"<<sum/n<<",\"variance\":"<<squares/n-(sum/n)*(sum/n)<<'}';}
};
int main()
{
  gz::math::Rand::Seed(12345);
  std::cout<<std::setprecision(17)<<"{\"gz_sensors_version\":\""<<GZ_SENSORS_VERSION_FULL<<"\",\"pressure\":[";
  // world-up height, explicit API reference, noise mean, stddev, precision, SDF-only reference
  const double pressures[][6]={{0,0,0,0,0,0},{-1000,0,0,0,0,0},{489.4,0,0,0,0,0},{1000,0,0,0,0,0},{11000,0,0,0,0,0},{15000,0,0,0,0,0},{0,1000,0,0,0,0},{400,250,0,0,0,0},{1000,0,3.5,0,0,0},{1000,0,3.5,0,2,0},{1000,0,0,4,0,0},{0,0,0,0,0,500}};
  int index=0;bool first=true;
  for(const auto& p:pressures)
  {
    const auto topic="/xovium_reference/pressure/"+std::to_string(index++);
    sdf::Sensor config;config.SetName("reference_pressure");config.SetType(sdf::SensorType::AIR_PRESSURE);config.SetTopic(topic);
    sdf::AirPressure spec;spec.SetReferenceAltitude(p[5]);spec.SetPressureNoise(Noise(p[2],p[3],p[4]));config.SetAirPressureSensor(spec);
    gz::sensors::AirPressureSensor sensor;if(!sensor.Load(config)||!sensor.Init())throw std::runtime_error("Pressure load failed");
    const auto loadedReference=sensor.ReferenceAltitude();sensor.SetReferenceAltitude(p[1]);sensor.SetPose({0,0,p[0],0,0,0});
    Inbox<gz::msgs::FluidPressure> inbox(topic);const auto msg=inbox.Sample(sensor);
    if(!first)std::cout<<',';first=false;
    std::cout<<"{\"height\":"<<p[0]<<",\"reference\":"<<p[1]<<",\"mean\":"<<p[2]<<",\"stddev\":"<<p[3]<<",\"precision\":"<<p[4]<<",\"sdf_reference\":"<<p[5]<<",\"loaded_reference\":"<<loadedReference<<",\"pressure\":"<<msg.pressure()<<",\"variance\":"<<msg.variance()<<",\"stamp_ns\":"<<msg.header().stamp().nsec()<<'}';
  }
  struct Physics{V velocity{},wind{},rates{},position{},mount{},mountRpy{},bodyRpy{},com{};double mean=0,precision=0;};
  const Physics cases[]={
    {},{{20,0,0}},{{20,0,0},{5,0,0}},{{20,0,0},{30,0,0}},{{20,0,0},{-5,0,0}},{{20,0,0},{0,15,0}},
    {{20,0,0},{5,0,0},{},{},{},{0,0,M_PI/2}},{{20,0,0},{5,0,0},{},{},{},{},{.2,-.4,1.3}},
    {{20,0,0},{1,2,3},{.2,-.3,.4},{0,0,-1000},{2,-1,.5},{.3,-.4,.5},{.2,.4,-.6},{.2,.3,.1}},
    {{20,0,0},{},{},{0,0,1000}},{{20,0,0},{},{},{0,0,-11000}},{{20,0,0},{},{},{0,0,-15000}},
    {{20,0,0},{},{},{},{},{},{},{},.02},{{-20,0,0},{},{},{},{},{},{},{},.02,.1}};
  std::cout<<"],\"airspeed\":[";first=true;index=0;
  for(const auto& p:cases)
  {
    const auto topic="/xovium_reference/airspeed/"+std::to_string(index++);
    sdf::Sensor config;config.SetName("reference_airspeed");config.SetType(sdf::SensorType::AIR_SPEED);config.SetTopic(topic);
    sdf::AirSpeed spec;spec.SetPressureNoise(Noise(p.mean,0,p.precision));config.SetAirSpeedSensor(spec);
    gz::sensors::AirSpeedSensor sensor;if(!sensor.Load(config)||!sensor.Init())throw std::runtime_error("Airspeed load failed");
    const Q body(p.bodyRpy),mount(p.mountRpy.X(),-p.mountRpy.Y(),-p.mountRpy.Z()),orientation=body*mount;
    const V position=p.position+body.RotateVector({p.mount.X(),-p.mount.Y(),-p.mount.Z()});
    const V velocity=p.velocity+p.rates.Cross(position-p.com),localVelocity=orientation.Inverse().RotateVector(velocity);
    const Q nedToEnu(M_PI,0,M_PI/2),fluToFrd(M_PI,0,0);
    sensor.SetPose({{position.Y(),position.X(),-position.Z()},nedToEnu*orientation*fluToFrd});
    sensor.SetVelocity({localVelocity.X(),-localVelocity.Y(),-localVelocity.Z()});sensor.SetWindVelocity({p.wind.Y(),p.wind.X(),-p.wind.Z()});
    Inbox<gz::msgs::AirSpeed> inbox(topic);const auto msg=inbox.Sample(sensor);
    if(!first)std::cout<<',';first=false;
    std::cout<<"{\"velocity\":";Vector(p.velocity);std::cout<<",\"wind\":";Vector(p.wind);std::cout<<",\"rates\":";Vector(p.rates);std::cout<<",\"position\":";Vector(p.position);std::cout<<",\"mount\":";Vector(p.mount);std::cout<<",\"mount_rpy\":";Vector(p.mountRpy);std::cout<<",\"body_rpy\":";Vector(p.bodyRpy);std::cout<<",\"com\":";Vector(p.com);
    std::cout<<",\"mean\":"<<p.mean<<",\"precision\":"<<p.precision<<",\"pressure\":"<<msg.diff_pressure()<<",\"temperature\":"<<msg.temperature()<<",\"stamp_ns\":"<<msg.header().stamp().nsec()<<'}';
  }
  std::cout<<"],\"noise\":{";
  {
    sdf::Sensor config;config.SetName("pressure_noise");config.SetType(sdf::SensorType::AIR_PRESSURE);config.SetTopic("/xovium_reference/pressure/noise");sdf::AirPressure spec;spec.SetPressureNoise(Noise(3,4));config.SetAirPressureSensor(spec);
    gz::sensors::AirPressureSensor sensor;if(!sensor.Load(config)||!sensor.Init())throw std::runtime_error("Pressure noise load failed");Inbox<gz::msgs::FluidPressure> inbox(config.Topic());Moments stats;
    for(int i=0;i<6000;++i)stats.Add(inbox.Sample(sensor,4000+20000LL*i).pressure()-101325);
    std::cout<<"\"pressure\":";stats.Print();
  }
  {
    sdf::Sensor config;config.SetName("airspeed_noise");config.SetType(sdf::SensorType::AIR_SPEED);config.SetTopic("/xovium_reference/airspeed/noise");sdf::AirSpeed spec;spec.SetPressureNoise(Noise(.03,.04));config.SetAirSpeedSensor(spec);
    gz::sensors::AirSpeedSensor sensor;if(!sensor.Load(config)||!sensor.Init())throw std::runtime_error("Airspeed noise load failed");Inbox<gz::msgs::AirSpeed> inbox(config.Topic());Moments stats;
    for(int i=0;i<6000;++i)stats.Add(inbox.Sample(sensor,4000+20000LL*i).diff_pressure());
    std::cout<<",\"airspeed\":";stats.Print();
  }
  std::cout<<"}}\n";
}
