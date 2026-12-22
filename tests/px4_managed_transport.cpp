#include "ue_px4/mavlink_link.hpp"
#include <common/mavlink.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <poll.h>
#include <unistd.h>
#include <vector>
#include <array>
#include <iostream>
#include <stdexcept>
#include <limits>
using namespace ue_px4;
void require(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
bool close(double a,double b,double tolerance=1.e-5){return std::abs(a-b)<=tolerance;}
std::vector<mavlink_message_t> receive(int fd){std::vector<mavlink_message_t> out;mavlink_message_t parser{},message{};mavlink_status_t state{},status{};std::array<std::uint8_t,4096> buffer;for(;;){pollfd p{fd,POLLIN,0};if(poll(&p,1,10)<=0)break;const auto n=recv(fd,buffer.data(),buffer.size(),MSG_DONTWAIT);require(n>0,"socket closed");for(int i=0;i<n;++i)if(mavlink_frame_char_buffer(&parser,&state,buffer[i],&message,&status)==MAVLINK_FRAMING_OK)out.push_back(message);}return out;}
const mavlink_message_t* find(const std::vector<mavlink_message_t>& messages,std::uint32_t id){const mavlink_message_t* found=nullptr;for(const auto& m:messages)if(m.msgid==id){require(!found,"duplicate message");found=&m;}return found;}
int main(){try{
 MavlinkLink link;std::string error;require(link.listen(0,error),"listen");int fd=socket(AF_INET,SOCK_STREAM,0);sockaddr_in address{};address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);address.sin_port=htons(link.port());require(connect(fd,reinterpret_cast<sockaddr*>(&address),sizeof(address))==0,"connect");require(link.accept_client(1,error),"accept");
 State truth;truth.velocity_ned_mps={20,0,0};std::uint64_t time=1000000;require(link.send_state(truth,time,error),"baseline send");auto messages=receive(fd);mavlink_hil_sensor_t sensor{};mavlink_msg_hil_sensor_decode(find(messages,MAVLINK_MSG_ID_HIL_SENSOR),&sensor);require(sensor.id==0&&sensor.time_usec==time&&sensor.fields_updated==0x1FFF,"unchanged primary clock");require(close(sensor.zacc,-gravity)&&close(sensor.xmag,.215),"unchanged legacy fields");require(find(messages,MAVLINK_MSG_ID_HIL_GPS)&&find(messages,MAVLINK_MSG_ID_HIL_STATE_QUATERNION),"legacy GPS and truth");
 ManagedSensorFrame f;f.imu=f.magnetometer=f.barometer=f.airspeed=f.gps=SensorInput::Measurement;f.specific_force_body_mps2={1,2,-3};f.angular_velocity_body_radps={.1,.2,.3};f.magnetic_field_body_tesla={1.e-5,-2.e-5,3.e-5};f.pressure_pa=98012;f.temperature_k=300;f.pressure_altitude_m=234;f.differential_pressure_pa=-12.5;
 f.gps_sample={time+4000,51.2345678,-12.3456789,123.456,{3,4,-5},1.23,2.34,1,7};f.has_distance=true;f.distance={time+4000,.1,100,4.56,.0004,.1,.2,{1,0,0,0},100,42,100};
 time+=4000;require(link.send_state(truth,time,error,&f),"managed send");messages=receive(fd);mavlink_msg_hil_sensor_decode(find(messages,MAVLINK_MSG_ID_HIL_SENSOR),&sensor);require(sensor.time_usec==time&&sensor.id==0&&sensor.fields_updated==0x1FFF,"managed primary clock");require(close(sensor.xacc,1)&&close(sensor.yacc,2)&&close(sensor.zacc,-3)&&close(sensor.zgyro,.3),"managed IMU");require(close(sensor.xmag,.1)&&close(sensor.ymag,-.2)&&close(sensor.zmag,.3),"tesla to gauss");require(close(sensor.abs_pressure,980.12,.0001)&&close(sensor.temperature,26.85)&&close(sensor.pressure_alt,234)&&close(sensor.diff_pressure,-.125),"SI atmosphere conversions");
 mavlink_hil_gps_t gps{};mavlink_msg_hil_gps_decode(find(messages,MAVLINK_MSG_ID_HIL_GPS),&gps);require(gps.time_usec==time&&gps.fix_type==1&&gps.satellites_visible==7&&gps.lat==512345678&&gps.lon==-123456789&&gps.alt==123456&&gps.eph==123&&gps.epv==234&&gps.vel==500&&gps.vn==300&&gps.ve==400&&gps.vd==-500,"managed no-fix GPS and units");
 mavlink_distance_sensor_t dist{};mavlink_msg_distance_sensor_decode(find(messages,MAVLINK_MSG_ID_DISTANCE_SENSOR),&dist);require(dist.time_boot_ms==time/1000&&dist.min_distance==10&&dist.max_distance==10000&&dist.current_distance==456&&dist.covariance==4&&dist.id==42&&dist.orientation==100&&dist.quaternion[0]==1&&dist.signal_quality==100,"distance transport");require(messages.front().msgid==MAVLINK_MSG_ID_HIL_SENSOR,"clock precedes extra managed streams");
 for(int mask=0;mask<32;++mask){ManagedSensorFrame none;none.imu=(mask&1)?SensorInput::NoUpdate:SensorInput::Bridge;none.magnetometer=(mask&2)?SensorInput::NoUpdate:SensorInput::Bridge;none.barometer=(mask&4)?SensorInput::NoUpdate:SensorInput::Bridge;none.airspeed=(mask&8)?SensorInput::NoUpdate:SensorInput::Bridge;none.gps=(mask&16)?SensorInput::NoUpdate:SensorInput::Bridge;time+=4000;require(link.send_state(truth,time,error,&none),"suppress send");messages=receive(fd);mavlink_msg_hil_sensor_decode(find(messages,MAVLINK_MSG_ID_HIL_SENSOR),&sensor);std::uint32_t expected=0x1FFF;if(mask&1)expected&=~0x3F;if(mask&2)expected&=~0x1C0;if(mask&4)expected&=~0x1A00;if(mask&8)expected&=~0x400;require(sensor.fields_updated==expected&&sensor.time_usec==time&&sensor.id==0,"independent group masks and uninterrupted clock");if(mask&16)require(!find(messages,MAVLINK_MSG_ID_HIL_GPS),"GPS suppressed");}
 for(double distance:{std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()}){time+=4000;f.gps_sample.time_us=time;f.distance.time_us=time;f.distance.distance_m=distance;require(link.send_state(truth,time,error,&f),"invalid-range sentinel send");messages=receive(fd);mavlink_msg_distance_sensor_decode(find(messages,MAVLINK_MSG_ID_DISTANCE_SENSOR),&dist);require(dist.current_distance==(distance>0?10001:9),"sentinel outside declared range");}
 time+=4000;f.gps_sample.time_us=time;f.distance.time_us=time;f.specific_force_body_mps2.x=1000;require(!link.send_state(truth,time,error,&f),"FIFO overflow rejected");require(receive(fd).empty(),"invalid input sends no partial packets");f.specific_force_body_mps2.x=1;require(link.send_state(truth,time,error,&f),"rejected packet did not advance clock");receive(fd);
 f.distance.distance_m=std::numeric_limits<double>::quiet_NaN();require(!valid(f,time),"NaN range rejected");f.distance.distance_m=4;f.gps_sample.velocity_ned_mps.x=328;require(!valid(f,time),"GPS int16 overflow rejected");
 // Managed measurements must never replace physical ground truth.
 f.gps_sample.velocity_ned_mps.x=3;time+=20000;f.gps_sample.time_us=f.distance.time_us=time;require(link.send_state(truth,time,error,&f),"truth send");messages=receive(fd);mavlink_hil_state_quaternion_t ground{};mavlink_msg_hil_state_quaternion_decode(find(messages,MAVLINK_MSG_ID_HIL_STATE_QUATERNION),&ground);require(ground.vx==2000&&ground.lat!=512345678,"physical truth remains independent");

 // Optical flow is an optional independent packet, after the 4 ms clock. Its
 // 64-bit capture time and integration span must survive all conversions.
 require(!find(messages,MAVLINK_MSG_ID_HIL_OPTICAL_FLOW),"no unselected optical flow");
 time=std::uint64_t(UINT32_MAX)+1000000;
 ManagedSensorFrame flow;flow.has_optical_flow=true;flow.optical_flow={time-12000,50000,.0123,-.0456,{.001,-.002,.003},true,201};
 require(link.send_state(truth,time,error,&flow),"flow packet send");messages=receive(fd);
 const auto* flow_packet=find(messages,MAVLINK_MSG_ID_HIL_OPTICAL_FLOW);require(flow_packet,"flow packet present with verified CRC");
 mavlink_hil_optical_flow_t optical{};mavlink_msg_hil_optical_flow_decode(flow_packet,&optical);
 require(optical.time_usec==time-12000&&optical.integration_time_us==50000,"capture epoch and integration retained");
 require(close(optical.integrated_x,.0123)&&close(optical.integrated_y,-.0456),"flow radians unchanged");
 require(close(optical.integrated_xgyro,.001)&&close(optical.integrated_ygyro,-.002)&&close(optical.integrated_zgyro,.003),"body gyro radians unchanged");
 require(optical.quality==201&&optical.sensor_id==0&&optical.distance<0&&optical.time_delta_distance_us==0,"quality and explicit unknown distance");
 bool seen_clock=false;for(const auto& message:messages){if(message.msgid==MAVLINK_MSG_ID_HIL_SENSOR)seen_clock=true;if(message.msgid==MAVLINK_MSG_ID_HIL_OPTICAL_FLOW)require(seen_clock,"clock must precede flow");}
 time+=4000;flow.optical_flow.time_us=time;flow.optical_flow.has_gyro=false;flow.optical_flow.quality=0;
 require(link.send_state(truth,time,error,&flow),"quality-zero and unavailable gyro send");messages=receive(fd);flow_packet=find(messages,MAVLINK_MSG_ID_HIL_OPTICAL_FLOW);require(flow_packet,"quality-zero diagnostic packet");mavlink_msg_hil_optical_flow_decode(flow_packet,&optical);
 require(optical.quality==0&&optical.integration_time_us==50000&&std::isnan(optical.integrated_xgyro)&&std::isnan(optical.integrated_ygyro)&&std::isnan(optical.integrated_zgyro),"quality zero keeps interval and unavailable gyro uses NaNs");
 time+=4000;
 for(int variant=0;variant<6;++variant){auto bad=flow;switch(variant){case 0:bad.optical_flow.time_us=time+1;break;case 1:bad.optical_flow.integration_time_us=0;break;case 2:bad.optical_flow.time_us=1;break;case 3:bad.optical_flow.integrated_x_rad=std::numeric_limits<double>::quiet_NaN();break;case 4:bad.optical_flow.integrated_y_rad=1.e100;break;case 5:bad.optical_flow.has_gyro=true;bad.optical_flow.integrated_gyro_body_rad.x=std::numeric_limits<double>::infinity();break;}
 require(!link.send_state(truth,time,error,&bad),"invalid flow transaction rejected");require(receive(fd).empty(),"invalid flow emits no partial clock or data");}
 flow.optical_flow.time_us=time;require(link.send_state(truth,time,error,&flow),"flow rejection did not advance clock");receive(fd);
 // A stationary simulated aircraft should have barometer measurement noise,
 // while truth and intentionally stuck or absent managed sensors stay intact.
 const auto atmosphere=sample_sensors(truth);
 double sum=0.,squares=0.;
 int count=0,repeated=0;
 float previous=0;
 for (int batch=0;batch<32;++batch) {
    for (int j=0;j<64;++j) {
        time+=4000;
        require(link.send_state(truth,time,error),"stationary barometer send");
    }
    for (const auto& packet:receive(fd)) {
        if (packet.msgid!=MAVLINK_MSG_ID_HIL_SENSOR) continue;
        mavlink_msg_hil_sensor_decode(&packet,&sensor);
        const double pa=(sensor.abs_pressure-atmosphere.pressure_hpa)*100.;
        sum+=pa; squares+=pa*pa; ++count;
        repeated=sensor.abs_pressure==previous ? repeated+1 : 0;
        previous=sensor.abs_pressure;
        require(repeated<32,"unexpected stationary pressure plateau");
        require(std::abs(sensor.pressure_alt-atmosphere.altitude_m+pa*.09)<.03,"pressure and pressure altitude agree");
    }
 }
 require(count==2048 && std::abs(sum/count)<.1 && std::abs(std::sqrt(squares/count)-1.)<.1,
         "bridge pressure noise should be centred with 1 Pa RMS");
 ManagedSensorFrame fixed;
 fixed.barometer=SensorInput::Measurement;
 fixed.pressure_pa=95500.;
 fixed.pressure_altitude_m=493.;
 for (int i=0;i<64;++i) {
    time+=4000;
    require(link.send_state(truth,time,error,&fixed),"fixed managed barometer");
 }
 count=0;
 for (const auto& packet:receive(fd)) {
    if(packet.msgid!=MAVLINK_MSG_ID_HIL_SENSOR) continue;
    mavlink_msg_hil_sensor_decode(&packet,&sensor);
    require(sensor.abs_pressure==955.f && sensor.pressure_alt==493.f,"preserve routed stuck barometer");
    ++count;
 }
 require(count==64,"all managed readings delivered");
 std::cout<<"Stationary pressure noise: mean "<<sum/2048<<" Pa, RMS "<<std::sqrt(squares/2048)<<" Pa. Fixed managed readings unchanged.\n";
 close(fd);link.close();std::cout<<"Managed transport: baseline, SI conversions, no-fix GPS, 32 freshness masks, range sentinels, transactional rejection independent truth, optical-flow timestamps/units/availability and transactional rejection passed\n";return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
