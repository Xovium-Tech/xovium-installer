#pragma once
#include "flight_model.hpp"
#include <cstdint>
#include <limits>

namespace ue_px4 {
// Bridge preserves the original derived flight sensor. Measurement supplies a
// fresh managed value; NoUpdate clears its freshness bits without changing time.
enum class SensorInput : std::uint8_t { Bridge, Measurement, NoUpdate };
struct ManagedGps {
    std::uint64_t time_us=0;
    double latitude_deg=0,longitude_deg=0,altitude_m=0;
    Vec3 velocity_ned_mps;
    double horizontal_accuracy_m=0,vertical_accuracy_m=0;
    std::uint8_t fix_type=3,satellites=255;
};
struct ManagedDistance {
    std::uint64_t time_us=0;
    double min_m=.1,max_m=100,distance_m=0,variance_m2=0,horizontal_fov=0,vertical_fov=0;
    Quat sensor_to_body;
    std::uint8_t orientation=100,id=0,quality=0;
};
struct ManagedOpticalFlow {
    std::uint64_t time_us=0;
    std::uint32_t integration_time_us=0;
    // RH angular flow about body X/Y; already mounting-compensated.
    double integrated_x_rad=0,integrated_y_rad=0;
    Vec3 integrated_gyro_body_rad;
    bool has_gyro=false;
    std::uint8_t quality=0;
};
struct ManagedSensorFrame {
    SensorInput imu=SensorInput::Bridge,magnetometer=SensorInput::Bridge;
    SensorInput barometer=SensorInput::Bridge,airspeed=SensorInput::Bridge,gps=SensorInput::Bridge;
    Vec3 specific_force_body_mps2,angular_velocity_body_radps,magnetic_field_body_tesla;
    double pressure_pa=101325,temperature_k=288.15,pressure_altitude_m=0,differential_pressure_pa=0;
    ManagedGps gps_sample;
    bool has_distance=false;
    ManagedDistance distance;
    bool has_optical_flow=false;
    ManagedOpticalFlow optical_flow;
};
inline bool transport_float(double v) {return std::isfinite(v)&&std::abs(v)<=std::numeric_limits<float>::max();}
inline bool transport_vector(Vec3 v) {return transport_float(v.x)&&transport_float(v.y)&&transport_float(v.z);}
inline bool valid_imu(Vec3 a,Vec3 g) {
    // PX4 v1.16 primary simulator IMU converts these to signed 16-bit FIFO.
    const double accel_max=32767.*gravity/2048.,gyro_max=32767.*(2000.*pi/180.)/32768.;
    return finite(a)&&finite(g)&&std::max({std::abs(a.x),std::abs(a.y),std::abs(a.z)})<=accel_max
        &&std::max({std::abs(g.x),std::abs(g.y),std::abs(g.z)})<=gyro_max;
}
inline bool valid_gps(const ManagedGps& g,std::uint64_t time) {
    return g.time_us>0&&g.time_us<=time&&std::isfinite(g.latitude_deg)&&std::abs(g.latitude_deg)<=90
        &&std::isfinite(g.longitude_deg)&&std::abs(g.longitude_deg)<=180&&std::isfinite(g.altitude_m)&&std::abs(g.altitude_m)<=2147483.647
        &&finite(g.velocity_ned_mps)&&std::max({std::abs(g.velocity_ned_mps.x),std::abs(g.velocity_ned_mps.y),std::abs(g.velocity_ned_mps.z)})<=327.67
        &&std::isfinite(g.horizontal_accuracy_m)&&g.horizontal_accuracy_m>=0&&std::isfinite(g.vertical_accuracy_m)&&g.vertical_accuracy_m>=0&&g.fix_type<=8;
}
inline bool valid_distance(const ManagedDistance& d,std::uint64_t time) {
    const auto q=d.sensor_to_body;const double n=q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z;
    return d.time_us>0&&d.time_us<=time&&std::isfinite(d.min_m)&&std::isfinite(d.max_m)&&d.min_m>=.01&&d.max_m>d.min_m&&d.max_m<=655.34&&std::round(d.max_m*100)>std::round(d.min_m*100)
        &&!std::isnan(d.distance_m)&&(!std::isfinite(d.distance_m)||(d.distance_m>=d.min_m&&d.distance_m<=d.max_m))
        &&std::isfinite(d.variance_m2)&&d.variance_m2>=0&&std::isfinite(n)&&std::abs(n-1)<1.e-6
        &&std::isfinite(d.horizontal_fov)&&d.horizontal_fov>=0&&d.horizontal_fov<=2*pi
        &&std::isfinite(d.vertical_fov)&&d.vertical_fov>=0&&d.vertical_fov<=pi&&d.quality<=100;
}
inline bool valid_optical_flow(const ManagedOpticalFlow& f,std::uint64_t time) {
    return f.time_us>0&&f.time_us<=time&&f.integration_time_us>0&&f.integration_time_us<=f.time_us
        &&transport_float(f.integrated_x_rad)&&transport_float(f.integrated_y_rad)
        &&(!f.has_gyro||transport_vector(f.integrated_gyro_body_rad));
}
inline bool valid(const ManagedSensorFrame& f,std::uint64_t time) {
    const auto mode=[](SensorInput m){return m==SensorInput::Bridge||m==SensorInput::Measurement||m==SensorInput::NoUpdate;};
    return mode(f.imu)&&mode(f.magnetometer)&&mode(f.barometer)&&mode(f.airspeed)&&mode(f.gps)
        &&(f.imu!=SensorInput::Measurement||valid_imu(f.specific_force_body_mps2,f.angular_velocity_body_radps))
        &&(f.magnetometer!=SensorInput::Measurement||transport_vector(f.magnetic_field_body_tesla*10000.))
        &&(f.barometer!=SensorInput::Measurement||(transport_float(f.pressure_pa)&&f.pressure_pa>0&&transport_float(f.temperature_k)&&f.temperature_k>0&&transport_float(f.pressure_altitude_m)))
        &&(f.airspeed!=SensorInput::Measurement||transport_float(f.differential_pressure_pa))
        &&(f.gps!=SensorInput::Measurement||valid_gps(f.gps_sample,time))&&(!f.has_distance||valid_distance(f.distance,time))
        &&(!f.has_optical_flow||valid_optical_flow(f.optical_flow,time));
}
}
