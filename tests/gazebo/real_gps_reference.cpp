// Runs the unmodified pinned Xovium-Tech receiver and Gazebo Math 9 coordinate adapter.
#include "real_gps/core/Receiver.hh"
#include "real_gps/adapters/gzsim/Coordinates.hh"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <cmath>
#include <array>
using namespace real_gps;
void Vec(const core::Vec3& v) { std::cout << '[' << v.x << ',' << v.y << ',' << v.z << ']'; }
void Geo(const gz::math::Vector3d& v) { std::cout << '[' << v.X() << ',' << v.Y() << ',' << v.Z() << ']'; }
void Yuma(const std::string& path)
{
  core::Config c; const auto satellites=core::SyntheticGpsConstellation(core::UnixToGpsSeconds(c.epochUnixSeconds,c.gpsUtcLeapSeconds));
  std::ofstream out(path); out << "# Synthetic test constellation, NOT a real satellite almanac.\n" << std::setprecision(17);
  for (const auto& s:satellites)
    out << "ID: " << s.prn << "\nHealth: " << s.health << "\nEccentricity: " << s.eccentricity
        << "\nTime of Applicability(s): " << s.timeOfApplicabilitySeconds << "\nOrbital Inclination(rad): " << s.inclinationRad
        << "\nRate of Right Ascen(r/s): " << s.rightAscensionRateRadPerSec << "\nSQRT(A) (m 1/2): " << s.sqrtSemiMajorAxis
        << "\nRight Ascen at Week(rad): " << s.rightAscensionAtWeekRad << "\nArgument of Perigee(rad): " << s.argumentOfPerigeeRad
        << "\nMean Anom(rad): " << s.meanAnomalyRad << "\nAf0(s): " << s.clockBiasSeconds << "\nAf1(s/s): " << s.clockDriftSecondsPerSecond << "\nweek: " << s.gpsWeek << "\n\n";
  if (!out) throw std::runtime_error("cannot write test Yuma file");
}
int main(int argc,char** argv)
{
  if(argc!=2) return 2; Yuma(argv[1]);
  std::cout << std::setprecision(17) << "{\"source_commit\":\"68f8cfb9cfc9e0b3b4e710f392e98b2ab3637bd7\",\"geographic\":[";
  bool first=true;
  // origin LLA, world NED position, world NED velocity
  const double cases[][9]={{47.397742,8.545594,489.4,0,0,0,10,20,3},{47.397742,8.545594,489.4,1000,-2000,-300,5,7,-1},{80,179.99,0,500,50000,-50,30,20,1},{-90,0,100,0,0,0,1,2,3},{0,0,0,100000,200000,-10000,100,200,-5},{-35,-170,1500,-30000,-50000,1000,40,-15,7}};
  for(const auto& c:cases)
  {
    gz::math::SphericalCoordinates frame(gz::math::SphericalCoordinates::EARTH_WGS84,gz::math::Angle(c[0]*M_PI/180),gz::math::Angle(c[1]*M_PI/180),c[2],gz::math::Angle(0));
    const auto p=gzsim::Geodetic(frame,{c[4],c[3],-c[5]});
    const auto v=gzsim::VelocityEnu(frame,{c[7],c[6],-c[8]},p.X(),p.Y());
    if(!first)std::cout<<',';first=false;
    std::cout<<"{\"input\":[";for(int i=0;i<9;++i){if(i)std::cout<<',';std::cout<<c[i];}std::cout<<"],\"lla\":";Geo(p);std::cout<<",\"velocity_enu\":";Geo(v);std::cout<<'}';
  }
  std::cout<<"],\"receiver\":[";first=true;
  for(int scenario=0;scenario<8;++scenario)
  {
    core::Config c;
    if(scenario<5)c.quality=static_cast<core::Quality>(scenario);
    if(scenario==5)c.elevationMaskDeg=90;
    if(scenario==6){core::DegradationZone z;z.latitudeDeg=47.397742;z.longitudeDeg=8.545594;z.quality=core::Quality::Denied;c.zones.push_back(z);}
    if(scenario==7)c.almanacPath=argv[1];
    core::Receiver r(c);
    for(double t:{0.,.2,30.,60.,90.})
    {
      auto m=r.Sample(t,47.397742,8.545594,489.4,{20,10,-3});
      if(!first)std::cout<<',';first=false;
      std::cout<<"{\"scenario\":"<<scenario<<",\"time\":"<<t<<",\"fix\":"<<m.fixType<<",\"visible\":"<<m.satellitesVisible<<",\"used\":"<<m.satellitesUsed
        <<",\"valid\":"<<(m.valid?"true":"false")<<",\"spoofing\":"<<(m.spoofing?"true":"false")<<",\"hdop\":"<<m.hdop<<",\"vdop\":"<<m.vdop
        <<",\"eph\":"<<m.ephM<<",\"epv\":"<<m.epvM<<",\"speed_accuracy\":"<<m.speedAccuracyMps<<'}';
    }
  }
  constexpr int count=12000;std::array<double,6> sum{},sq{},nextSum{},nextSq{},cross{};
  const auto truth=core::GeodeticToEcef(47.397742,8.545594,489.4);
  for(int i=0;i<count;++i)
  {
    core::Config c;c.seed=i+1;core::Receiver r(c);const auto m=r.Sample(0,47.397742,8.545594,489.4,{20,10,-3});
    if(!m.valid)throw std::runtime_error("reference statistics scenario has no fix");
    const auto noisy=core::GeodeticToEcef(m.latitudeDeg,m.longitudeDeg,m.altitudeM);
    const auto delta=core::EcefVectorToEnu({noisy.x-truth.x,noisy.y-truth.y,noisy.z-truth.z},47.397742,8.545594);
    const double v[]={delta.x,delta.y,delta.z,m.velocityEnuMps.x-20,m.velocityEnuMps.y-10,m.velocityEnuMps.z+3};
    const auto m2=r.Sample(.2,47.397742,8.545594,489.4,{20,10,-3});
    const auto p2=core::GeodeticToEcef(m2.latitudeDeg,m2.longitudeDeg,m2.altitudeM);
    const auto d2=core::EcefVectorToEnu({p2.x-truth.x,p2.y-truth.y,p2.z-truth.z},47.397742,8.545594);
    const double v2[]={d2.x,d2.y,d2.z,m2.velocityEnuMps.x-20,m2.velocityEnuMps.y-10,m2.velocityEnuMps.z+3};
    for(int j=0;j<6;++j){sum[j]+=v[j];sq[j]+=v[j]*v[j];nextSum[j]+=v2[j];nextSq[j]+=v2[j]*v2[j];cross[j]+=v[j]*v2[j];}
  }
  std::cout<<"],\"statistics_count\":"<<count<<",\"statistics\":[";
  for(int j=0;j<6;++j){if(j)std::cout<<',';const double mean=sum[j]/count;const double variance=sq[j]/count-mean*mean,nextMean=nextSum[j]/count,nextVariance=nextSq[j]/count-nextMean*nextMean;std::cout<<"["<<mean<<','<<variance<<','<<(cross[j]/count-mean*nextMean)/std::sqrt(variance*nextVariance)<<"]";}
  std::cout<<"]}\n";
}
