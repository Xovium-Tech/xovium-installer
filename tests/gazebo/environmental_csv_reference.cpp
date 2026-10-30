// Actual gz-common CSV/DataFrame and dynamically loaded gz-sim EnvironmentPreload.
// No native Unreal parser or interpolation code is used to produce expected data.
#include <gz/common/CSVStreams.hh>
#include <gz/common/DataFrame.hh>
#include <gz/sim/SystemLoader.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Environment.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/data_load_options.pb.h>
#include <sdf/Root.hh>
#include <sdf/Plugin.hh>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QFile>
#include <sstream>
#include <fstream>
#include <thread>
#include <algorithm>
namespace s=gz::sim;namespace c=s::components;using Frame=c::EnvironmentalData::FrameT;
QJsonArray Queries(const Frame& frame,const QJsonArray& queries)
{
 QJsonArray fields;auto names=frame.Keys();std::sort(names.begin(),names.end());
 for(const auto& name:names)
 {
  QJsonArray values;const auto& grid=frame[name];
  for(const auto& v:queries){const auto a=v.toArray();auto session=std::optional{grid.CreateSession()};if(!a[4].toBool())session=grid.StepTo(*session,a[0].toDouble());std::optional<double> value;if(session)value=grid.LookUp(*session,gz::math::Vector3d(a[1].toDouble(),a[2].toDouble(),a[3].toDouble()));QJsonObject o{{"query",a},{"session",bool(session)},{"value",value?QJsonValue(*value):QJsonValue(QJsonValue::Null)}};values.append(o);}
  fields.append(QJsonObject{{"name",QString::fromStdString(name)},{"queries",values}});
 }
 return fields;
}
QJsonObject Csv(QJsonObject input)
{
 const auto text=input["csv"].toString().toStdString();std::istringstream stream(text);QJsonArray rows;
 for(gz::common::CSVIStreamIterator it(stream),end;it!=end;++it){QJsonArray row;for(const auto& f:*it)row.append(QString::fromStdString(f));rows.append(row);}
 input["source_rows"]=rows;input["source_stream_eof"]=stream.eof();input["source_stream_fail"]=stream.fail();
 if(input["run_dataframe"].toBool())try
 {
  std::istringstream numeric(text);const auto columns=input["columns"].toArray();auto frame=gz::common::IO<Frame>::ReadFrom(gz::common::CSVIStreamIterator(numeric),gz::common::CSVIStreamIterator(),columns[0].toString().toStdString(),{columns[1].toString().toStdString(),columns[2].toString().toStdString(),columns[3].toString().toStdString()});input["source_fields"]=Queries(frame,input["queries"].toArray());input["source_loaded"]=true;
 }catch(const std::exception& e){input["source_loaded"]=false;input["source_error"]=QString::fromUtf8(e.what());}
 return input;
}
QJsonObject Preload(QJsonObject input)
{
 s::EntityComponentManager ecm;s::EventManager events;s::SystemLoader loader;
 auto world=ecm.CreateEntity();ecm.CreateComponent(world,c::World());const auto name=input["name"].toString().toStdString();ecm.CreateComponent(world,c::Name(name));
 sdf::Root root;root.LoadSdfString(input["sdf"].toString().toStdString());if(!root.WorldCount())throw std::runtime_error("missing reference world");auto w=*root.WorldByIndex(0);w.Element()->SetFilePath(input["world_path"].toString().toStdString());ecm.CreateComponent(world,c::WorldSdf(w));
 auto plugin=loader.LoadPlugin(sdf::Plugin("gz-sim-environment-preload-system","gz::sim::systems::EnvironmentPreload",""));if(!plugin)throw std::runtime_error("preload system missing");auto* conf=(*plugin)->QueryInterface<s::ISystemConfigure>();auto* pre=(*plugin)->QueryInterface<s::ISystemPreUpdate>();conf->Configure(world,w.Element()->GetElement("plugin"),ecm,events);s::UpdateInfo info;info.simTime=std::chrono::microseconds(4000);info.dt=std::chrono::microseconds(4000);pre->PreUpdate(info,ecm);
 auto snapshot=[&](){QJsonObject o;auto* environment=ecm.Component<c::Environment>(world);o["loaded"]=bool(environment);if(environment){const auto data=environment->Data();o["reference"]=int(data->reference);o["units"]=int(data->units);o["static_time"]=data->staticTime;o["fields"]=Queries(data->frame,input["queries"].toArray());}return o;};
 input["initial"]=snapshot();
 if(input.contains("reload_path"))
 {
  gz::transport::Node node;auto publisher=node.Advertise<gz::msgs::DataLoadPathOptions>("/world/"+name+"/environment");for(int i=0;i<100&&!publisher.HasConnections();++i)std::this_thread::sleep_for(std::chrono::milliseconds(10));if(!publisher.HasConnections())throw std::runtime_error("preload transport missing");
  gz::msgs::DataLoadPathOptions message;message.set_path(input["reload_path"].toString().toStdString());message.set_time("t");message.set_x("x");message.set_y("y");message.set_z("z");message.set_static_time(true);message.set_coordinate_type(gz::msgs::SphericalCoordinatesType::GLOBAL);message.set_units(gz::msgs::DataLoadPathOptions_DataAngularUnits_RADIANS);
  if(!publisher.Publish(message))throw std::runtime_error("preload publish failed");std::this_thread::sleep_for(std::chrono::milliseconds(150));info.simTime+=info.dt;pre->PreUpdate(info,ecm);input["after_reload"]=snapshot();
 }
 return input;
}
int main(int argc,char** argv)
{
 if(argc!=3)throw std::runtime_error("input and output paths required");QFile file(argv[1]);if(!file.open(QIODevice::ReadOnly))throw std::runtime_error("input missing");auto input=QJsonDocument::fromJson(file.readAll()).object();QJsonObject output{{"gz_common_version","7.4.0"},{"gz_sim_version","10.5.0"}};QJsonArray csv,preloads;
 for(const auto& v:input["csv"].toArray())csv.append(Csv(v.toObject()));for(const auto& v:input["preloads"].toArray())preloads.append(Preload(v.toObject()));output["csv"]=csv;output["preloads"]=preloads;QFile destination(argv[2]);if(!destination.open(QIODevice::WriteOnly))throw std::runtime_error("output unavailable");destination.write(QJsonDocument(output).toJson());
}
