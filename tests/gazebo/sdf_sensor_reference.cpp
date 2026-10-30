// Executes the pinned SDFormat parser and typed Sensor DOM. No native importer
// formulas or expected defaults are implemented here. Development reference only.
#include <sdf/sdf.hh>
#include <sdf/Sensor.hh>
#include <sdf/ParserConfig.hh>
#include <sdf/config.hh>
#include <tinyxml2.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <iterator>
#include <cmath>

namespace
{
void String(const std::string& text)
{
  std::cout << '"';
  for (unsigned char c:text)
  {
    switch(c)
    {
      case '"':std::cout<<"\\\"";break;case '\\':std::cout<<"\\\\";break;
      case '\n':std::cout<<"\\n";break;case '\r':std::cout<<"\\r";break;case '\t':std::cout<<"\\t";break;
      default:if(c<32)std::cout<<"\\u"<<std::hex<<std::setw(4)<<std::setfill('0')<<int(c)<<std::dec<<std::setfill(' ');else std::cout<<c;
    }
  }
  std::cout << '"';
}
void Number(double v){if(std::isfinite(v))std::cout<<v;else std::cout<<"null";}
void Vec(const gz::math::Vector3d& v){std::cout<<'[';Number(v.X());std::cout<<',';Number(v.Y());std::cout<<',';Number(v.Z());std::cout<<']';}
void Quat(const gz::math::Quaterniond& q){std::cout<<'[';Number(q.X());std::cout<<',';Number(q.Y());std::cout<<',';Number(q.Z());std::cout<<',';Number(q.W());std::cout<<']';}
void Errors(const sdf::Errors& errors)
{
  std::cout<<'[';bool first=true;
  for(const auto& e:errors){if(!first)std::cout<<',';first=false;std::cout<<"{\"code\":"<<int(e.Code())<<",\"message\":";String(e.Message());std::cout<<'}';}
  std::cout<<']';
}
void Param(const sdf::ParamPtr& p)
{
  std::cout<<"{\"type\":";String(p->GetTypeName());std::cout<<",\"text\":";String(p->GetAsString());std::cout<<",\"value\":";
  const auto& type=p->GetTypeName();
  if(type=="double"||type=="float"||type=="int"||type=="unsigned int"||type=="uint64_t")
  {double v=0;p->Get(v);Number(v);}
  else if(type=="bool"){bool v=false;p->Get(v);std::cout<<(v?"true":"false");}
  else if(type=="vector3"){gz::math::Vector3d v;p->Get(v);Vec(v);}
  else if(type=="pose"){gz::math::Pose3d v;p->Get(v);std::cout<<"{\"position\":";Vec(v.Pos());std::cout<<",\"quaternion_xyzw\":";Quat(v.Rot());std::cout<<'}';}
  else String(p->GetAsString());
  std::cout<<'}';
}
void Element(const sdf::ElementPtr& e)
{
  std::cout<<"{\"name\":";String(e->GetName());std::cout<<",\"attributes\":{";
  for(size_t i=0;i<e->GetAttributeCount();++i){if(i)std::cout<<',';const auto p=e->GetAttribute(i);String(p->GetKey());std::cout<<':';Param(p);}
  std::cout<<"},\"value\":";if(e->GetValue())Param(e->GetValue());else std::cout<<"null";
  std::cout<<",\"children\":[";bool first=true;
  for(auto child=e->GetFirstElement();child;child=child->GetNextElement()){if(!first)std::cout<<',';first=false;Element(child);}std::cout<<"]}";
}
void Sensors(const sdf::ElementPtr& e,bool& first)
{
  if(e->GetName()=="sensor")
  {
    if(!first)std::cout<<',';first=false;
    sdf::Sensor sensor;const auto errors=sensor.Load(e);
    std::cout<<"{\"load_errors\":";Errors(errors);std::cout<<",\"name\":";String(sensor.Name());
    std::cout<<",\"type\":";String(sensor.TypeStr());std::cout<<",\"update_rate\":";Number(sensor.UpdateRate());
    std::cout<<",\"topic\":";String(sensor.Topic());std::cout<<",\"frame_id\":";String(sensor.FrameId());
    std::cout<<",\"enable_metrics\":"<<(sensor.EnableMetrics()?"true":"false")<<",\"position\":";Vec(sensor.RawPose().Pos());
    std::cout<<",\"quaternion_xyzw\":";Quat(sensor.RawPose().Rot());std::cout<<",\"relative_to\":";String(sensor.PoseRelativeTo());
    std::cout<<",\"parsed_element\":";Element(e);
    if(errors.empty())
    {
      sdf::Errors serializationErrors;const auto normalized=sensor.ToElement(serializationErrors);
      std::cout<<",\"serialization_errors\":";Errors(serializationErrors);std::cout<<",\"typed_element\":";if(normalized)Element(normalized);else std::cout<<"null";
    }
    std::cout<<'}';return;
  }
  for(auto child=e->GetFirstElement();child;child=child->GetNextElement())Sensors(child,first);
}
}
int main(int argc,char** argv)
{
  if(argc!=2)return 2;
  std::ifstream input(argv[1]);if(!input)return 3;
  const std::string xml((std::istreambuf_iterator<char>(input)),{});
  tinyxml2::XMLDocument syntax;const bool xmlParsed=syntax.Parse(xml.c_str(),xml.size())==tinyxml2::XML_SUCCESS;
  sdf::SDFPtr document(new sdf::SDF);sdf::init(document);sdf::Errors errors;
  const bool parsed=sdf::readStringWithoutConversion(xml,document,errors);
  std::cout<<std::setprecision(17)<<"{\"sdformat_version\":";String(SDF_VERSION_FULL);
  std::cout<<",\"xml_parser_version\":\"10.0.0\",\"xml_parsed\":"<<(xmlParsed?"true":"false");
  std::cout<<",\"parsed\":"<<(parsed?"true":"false")<<",\"parse_errors\":";Errors(errors);std::cout<<",\"sensors\":[";
  bool first=true;if(parsed)Sensors(document->Root(),first);std::cout<<"]}\n";
}
