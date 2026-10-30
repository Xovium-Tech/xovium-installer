// Executes installed, version-pinned Gazebo implementations. No copied formulas.
#include <gz/sensors/AltimeterSensor.hh>
#include <gz/sensors/NavSatSensor.hh>
#include <gz/sensors/MagnetometerSensor.hh>
#include <sdf/NavSat.hh>
#include <sdf/Magnetometer.hh>
#include <gz/sensors/Noise.hh>
#include <gz/sensors/GaussianNoiseModel.hh>
#include <gz/sensors/config.hh>
#include <gz/math/Rand.hh>
#include <sdf/Sensor.hh>
#include <sdf/Altimeter.hh>
#include <sdf/Noise.hh>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

struct Stats
{
  double mean{}, variance{}, lag1{};
  explicit Stats(const std::vector<double>& samples)
  {
    for (auto x : samples) mean += x;
    mean /= samples.size();
    for (auto x : samples) variance += (x-mean)*(x-mean);
    variance /= samples.size();
    for (size_t i=1; i<samples.size(); ++i) lag1 += (samples[i]-mean)*(samples[i-1]-mean);
    lag1 /= (samples.size()-1)*variance;
  }
  void Print() const { std::cout << "{\"mean\":" << mean << ",\"variance\":" << variance << ",\"lag1\":" << lag1 << "}"; }
};
sdf::Sensor Altimeter(double positionMean=0, double velocityMean=0)
{
  sdf::Sensor s; s.SetName("xovium_reference_altimeter"); s.SetType(sdf::SensorType::ALTIMETER);
  s.SetTopic("/xovium_reference/altimeter"); s.SetUpdateRate(50);
  sdf::Altimeter a; sdf::Noise p,v; p.SetType(sdf::NoiseType::GAUSSIAN); v.SetType(sdf::NoiseType::GAUSSIAN);
  p.SetMean(positionMean); v.SetMean(velocityMean); a.SetVerticalPositionNoise(p); a.SetVerticalVelocityNoise(v); s.SetAltimeterSensor(a);
  return s;
}
sdf::Noise MeanNoise(double mean)
{
  sdf::Noise n;n.SetType(sdf::NoiseType::GAUSSIAN);n.SetMean(mean);return n;
}
void Navigation()
{
  std::cout << ",\"navsat\":[";bool first=true;
  // lat, lon, altitude, ENU velocity, horizontal/vertical position and velocity noise means
  const double cases[][10]={{47.397742,8.545594,489.4,20,10,-3,0,0,0,0},{-35,170,20,-5,7,2,.0003,1.25,.4,-.2},{0,179.999,0,0,0,0,.002,0,0,0},{80,-175,1250,12,-3,1,-.0001,-5,-.3,2}};
  for(const auto& c:cases)
  {
    sdf::Sensor cfg;cfg.SetName("reference_navsat");cfg.SetType(sdf::SensorType::NAVSAT);cfg.SetTopic("/xovium_reference/navsat");
    sdf::NavSat nav;nav.SetHorizontalPositionNoise(MeanNoise(c[6]));nav.SetVerticalPositionNoise(MeanNoise(c[7]));nav.SetHorizontalVelocityNoise(MeanNoise(c[8]));nav.SetVerticalVelocityNoise(MeanNoise(c[9]));cfg.SetNavSatSensor(nav);
    gz::sensors::NavSatSensor n;if(!n.Load(cfg)||!n.Init())throw std::runtime_error("navsat failed");
    n.SetPosition(gz::math::Angle(c[0]*M_PI/180),gz::math::Angle(c[1]*M_PI/180),c[2]);n.SetVelocity({c[3],c[4],c[5]});
    if(!n.Update(std::chrono::microseconds(4000)))throw std::runtime_error("navsat update failed");
    if(!first)std::cout<<',';first=false;std::cout<<'[';for(double v:c)std::cout<<v<<',';
    std::cout<<n.Latitude().Degree()<<','<<n.Longitude().Degree()<<','<<n.Altitude()<<','<<n.Velocity().X()<<','<<n.Velocity().Y()<<','<<n.Velocity().Z()<<']';
  }
  std::cout << "],\"magnetometer\":[";first=true;
  // world NED field, body FRD roll/pitch/yaw, mount FLU roll/pitch/yaw, sensor FRD noise means
  const double mags[][12]={{.0000215,.0000011,.0000427,0,0,0,0,0,0,0,0,0},{.1,-.2,.3,.2,-.4,1.1,0,0,0,0,0,0},{.0000215,.0000011,.0000427,.2,-.4,1.1,.3,.7,-.5,1.e-7,-2.e-7,3.e-7},{0,0,.00005,0,0,0,0,M_PI/2,0,0,0,0}};
  for(const auto& c:mags)
  {
    sdf::Sensor cfg;cfg.SetName("reference_mag");cfg.SetType(sdf::SensorType::MAGNETOMETER);cfg.SetTopic("/xovium_reference/mag");
    sdf::Magnetometer mag;mag.SetXNoise(MeanNoise(c[9]));mag.SetYNoise(MeanNoise(c[10]));mag.SetZNoise(MeanNoise(c[11]));cfg.SetMagnetometerSensor(mag);
    gz::sensors::MagnetometerSensor m;if(!m.Load(cfg)||!m.Init())throw std::runtime_error("magnetometer failed");
    const auto q=gz::math::Quaterniond(c[3],c[4],c[5])*gz::math::Quaterniond(c[6],-c[7],-c[8]);
    m.SetWorldPose(gz::math::Pose3d(gz::math::Vector3d::Zero,q));m.SetWorldMagneticField({c[0],c[1],c[2]});
    if(!m.Update(std::chrono::microseconds(4000)))throw std::runtime_error("magnetometer update failed");
    if(!first)std::cout<<',';first=false;std::cout<<'[';for(double v:c)std::cout<<v<<',';
    std::cout<<m.MagneticField().X()<<','<<m.MagneticField().Y()<<','<<m.MagneticField().Z()<<']';
  }
  std::cout << ']';
}
int main()
{
  std::cout << std::setprecision(17);
  std::cout << "{\"gz_sensors_version\":\"" << GZ_SENSORS_VERSION_FULL << "\",\"altimeter\":[";
  // height, velocity, reference, position noise mean, velocity noise mean
  const double cases[][5]={{0,0,0,0,0},{125,0,100,0,0},{-25,-3,10,0,0},{123.25,7.5,123.25,0,0},{1000,-12.5,-90,0,0},{12.5,1.25,2.5,.2,-.3}};
  bool first=true;
  for (const auto& row:cases)
  {
    gz::sensors::AltimeterSensor a;
    if (!a.Load(Altimeter(row[3],row[4])) || !a.Init()) throw std::runtime_error("altimeter load failed");
    a.SetVerticalReference(row[2]); a.SetPosition(row[0]); a.SetVerticalVelocity(row[1]);
    if (!a.Update(std::chrono::microseconds(4000),true)) throw std::runtime_error("altimeter update failed");
    if (!first) std::cout << ','; first=false;
    std::cout << "[" << row[0] << ',' << row[1] << ',' << row[2] << ',' << row[3] << ',' << row[4] << ',' << a.VerticalPosition() << ',' << a.VerticalVelocity() << ']';
  }
  std::cout << "],\"quantized\":["; first=true;
  for (double precision:{.1,1.e-7,0.0}) for (double x:{.25,-.25,12.92,-12.92})
  {
    sdf::Noise cfg; cfg.SetType(sdf::NoiseType::GAUSSIAN); cfg.SetPrecision(precision);
    auto n=gz::sensors::NoiseFactory::NewNoiseModel(cfg);
    if (!first) std::cout << ','; first=false;
    std::cout << '[' << x << ',' << precision << ',' << n->Apply(x) << ']';
  }
  constexpr int count=200000; std::cout << "],\"statistics_count\":" << count << ",\"statistics\":{"; first=true;
  for (int kind=0;kind<3;++kind)
  {
    gz::math::Rand::Seed(1729); sdf::Noise cfg; cfg.SetType(sdf::NoiseType::GAUSSIAN);
    if (kind==0) { cfg.SetMean(.4); cfg.SetStdDev(.3); }
    if (kind==1) { cfg.SetBiasMean(2); cfg.SetBiasStdDev(.2); }
    if (kind==2) { cfg.SetDynamicBiasStdDev(.2); cfg.SetDynamicBiasCorrelationTime(.25); }
    auto noise=gz::sensors::NoiseFactory::NewNoiseModel(cfg); std::vector<double> samples; samples.reserve(count);
    for (int i=0;i<count+1000;++i)
    {
      if (kind==1) noise=gz::sensors::NoiseFactory::NewNoiseModel(cfg);
      double v=noise->Apply(0,.01); if (i>=1000) samples.push_back(v);
    }
    if (!first) std::cout << ','; first=false;
    std::cout << '\"' << (kind==0?"white":kind==1?"startup_bias":"correlated") << "\":"; Stats(samples).Print();
  }
  std::cout << "},\"altimeter_schedule\":["; first=true;
  for (double rate:{250,100,30})
  {
    auto cfg=Altimeter();cfg.SetUpdateRate(rate);gz::sensors::AltimeterSensor a;if (!a.Load(cfg)) return 2;
    int countUpdates=0;
    for (int64_t us=4000;us<=1000000;us+=4000) if (a.Update(std::chrono::microseconds(us),false)) ++countUpdates;
    if (!first) std::cout << ',';first=false;std::cout << '[' << rate << ',' << countUpdates << ']';
  }
  std::cout << "]"; Navigation(); std::cout << "}\n";
}
