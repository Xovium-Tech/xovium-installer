#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorSdfReader.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
using namespace XoviumSensors::Sdf;

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfSyntax,"Xovium.Sensors.SdfReaderSyntax",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfSyntax::RunTest(const FString&)
{
    FReader R;
    for(const auto* Xml:{TEXT(""),TEXT("<sensor>"),TEXT("<sensor><imu></sensor>"),TEXT("<sensor/><sensor/>"),TEXT("<sensor name='one' name='two'/>"),TEXT("<!DOCTYPE sensor [<!ENTITY author 'test'>]><sensor/>"),TEXT("<sensor>mixed<imu/></sensor>")})
        TestFalse(TEXT("Malformed or unsupported XML rejected"),R.Parse(Xml));
    FString Deep;for(int32 I=0;I<70;++I)Deep+=TEXT("<x>");for(int32 I=0;I<70;++I)Deep+=TEXT("</x>");TestFalse(TEXT("Bounded nesting"),R.Parse(Deep));
    TestTrue(TEXT("Namespace-style custom sensor attributes accepted as XML"),R.Parse(TEXT("<?xml version='1.0'?><!-- comment --><sensor name='x' type='custom' gz:type='dvl'/>")));
    FString Value;TestTrue(TEXT("Exact custom attribute"),R.Attribute(R.Root(),"gz:type",Value));TestEqual(TEXT("Decoded custom type"),Value,FString(TEXT("dvl")));
    TestTrue(TEXT("Built-in entities and text fragments"),R.Parse(TEXT("<sensor><text>a &amp; b &lt; c &#x41;<!-- comment -->d<![CDATA[<raw>]]></text></sensor>")));
    TestTrue(TEXT("Text read"),R.Text(R.Child(R.Root(),"text"),Value));TestEqual(TEXT("XML data preserved"),Value,FString(TEXT("a & b < c Ad<raw>")));TestTrue(TEXT("Fully consumed document"),R.Finish());
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfConsumption,"Xovium.Sensors.SdfReaderConsumption",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfConsumption::RunTest(const FString&)
{
    FReader R;FString Value;double Rate=0;
    TestTrue(TEXT("Valid XML"),R.Parse(TEXT("<sensor name='id' type='imu'><update_rate>500</update_rate><unknown/><imu mystery='1'/></sensor>")));
    R.Attribute(R.Root(),"name",Value,true);R.Attribute(R.Root(),"type",Value,true);R.Number(R.Child(R.Root(),"update_rate"),Rate);R.Child(R.Root(),"imu");
    TestFalse(TEXT("Unknown fields cannot silently disappear"),R.Finish());TestEqual(TEXT("Both unknown property diagnostics"),R.Diagnostics().Num(),2);
    TestTrue(TEXT("Attribute diagnostic identifies complete path"),R.Diagnostics()[1].Path.EndsWith(TEXT("/imu/@mystery")));
    R.Parse(TEXT("<sensor><update_rate>10</update_rate><update_rate>20</update_rate></sensor>"));R.Child(R.Root(),"update_rate");TestFalse(TEXT("Duplicate singleton rejected"),R.Finish());
    R.Parse(TEXT("<sensor><beam id='1'/><beam id='2'/></sensor>"));const auto Beams=R.Children(R.Root(),"beam");TestEqual(TEXT("Explicit repeated elements"),Beams.Num(),2);
    for(auto* Beam:Beams)R.Attribute(Beam,"id",Value,true);TestTrue(TEXT("Repeated known elements fully consumed"),R.Finish());
    R.Parse(TEXT("<sensor/>"));TestFalse(TEXT("Required attribute reported"),R.Attribute(R.Root(),"name",Value,true));R.Child(R.Root(),"imu",true);TestEqual(TEXT("Required fields both diagnosed"),R.Diagnostics().Num(),2);
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfNumbers,"Xovium.Sensors.SdfReaderNumbers",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfNumbers::RunTest(const FString&)
{
    double Value=9;
    for(const auto* Text:{TEXT("nan"),TEXT("inf"),TEXT("4garbage"),TEXT("1e"),TEXT("--1"),TEXT("1 2"),TEXT("0x10"),TEXT("1e999"),TEXT("1e-999"),TEXT(""),TEXT("."),TEXT("1,25")})
    {TestFalse(TEXT("Nonfinite or malformed decimal rejected"),FReader::StrictNumber(Text,Value));TestEqual(TEXT("Invalid number leaves output unchanged"),Value,9.);}
    TestTrue(TEXT("Signed exponent accepted"),FReader::StrictNumber(TEXT(" +1.25e-2 \n"),Value));TestEqual(TEXT("Exponent value"),Value,.0125);
    FReader R;R.Parse(TEXT("<sensor><pose>1 2 3 .1 -.2 .3</pose><bad>1 2 3 4 5</bad><flag>TRUE</flag><badflag>yes</badflag></sensor>"));TArray<double> Values={9};
    TestTrue(TEXT("Pose vector accepted"),R.Vector(R.Child(R.Root(),"pose"),6,Values));TestEqual(TEXT("Pose value"),Values[4],-.2);const auto Before=Values;
    TestFalse(TEXT("Partial pose rejected"),R.Vector(R.Child(R.Root(),"bad"),6,Values));TestTrue(TEXT("Rejected vector leaves output unchanged"),Values==Before);
    bool Flag=false;TestTrue(TEXT("SDFormat uppercase bool"),R.Boolean(R.Child(R.Root(),"flag"),Flag));TestTrue(TEXT("Boolean value"),Flag);TestFalse(TEXT("Unknown bool rejected"),R.Boolean(R.Child(R.Root(),"badflag"),Flag));TestTrue(TEXT("Rejected bool leaves output unchanged"),Flag);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfSourceXml,"Xovium.Sensors.SdfReaderSourceXml",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfSourceXml::RunTest(const FString&)
{
    static_assert(TINYXML2_MAJOR_VERSION==9,"Revalidate XML behavior if the Unreal parser changes.");
    FString Text;TSharedPtr<FJsonObject> Fixture;
    if(!TestTrue(TEXT("Actual pinned parser fixture"),FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-sdf-sensor-reference.json")))&&FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Fixture)))return false;
    int32 Cases=0,SourceSensors=0,RateValues=0,StrictRateRejections=0;
    for(const auto& Entry:Fixture->GetArrayField(TEXT("scenarios")))
    {
        const auto Case=Entry->AsObject();const auto Name=Case->GetStringField(TEXT("name"));FReader R;
        const auto Xml=TEXT("<sdf version=\"1.12\"><model name=\"model\"><link name=\"link\">")+Case->GetStringField(TEXT("fragment"))+TEXT("</link></model></sdf>\n");
        const bool Parsed=R.Parse(Xml);TestEqual(Name+TEXT(" XML acceptance agrees with source TinyXML2 10"),Parsed,Case->GetBoolField(TEXT("xml_parsed")));++Cases;
        if(!Parsed)continue;
        auto* Link=R.Child(R.Child(R.Root(),"model"),"link");const auto Sensors=R.Children(Link,"sensor");
        if(Name.StartsWith(TEXT("rate_")))
        {
            double Rate=9;const bool Accepted=R.Number(R.Child(Sensors[0],"update_rate"),Rate);
            const bool Reject=Name==TEXT("rate_nan")||Name==TEXT("rate_inf")||Name==TEXT("rate_4garbage")||Name==TEXT("rate_1e-999");
            TestEqual(Name+TEXT(" strict finite scalar contract"),Accepted,!Reject);
            if(Reject){++StrictRateRejections;TestEqual(TEXT("Rejected rate preserves output"),Rate,9.);}
            else{const auto Expected=Case->GetArrayField(TEXT("sensors"))[0]->AsObject()->GetNumberField(TEXT("update_rate"));TestEqual(Name+TEXT(" actual parsed rate"),Rate,Expected);++RateValues;}
        }
        if(!Case->GetBoolField(TEXT("parsed")))continue;
        const auto& Expected=Case->GetArrayField(TEXT("sensors"));TestEqual(Name+TEXT(" extracted sensor count"),Sensors.Num(),Expected.Num());
        for(int32 I=0;I<FMath::Min(Sensors.Num(),Expected.Num());++I)
        {
            FString SensorName,Type;R.Attribute(Sensors[I],"name",SensorName);R.Attribute(Sensors[I],"type",Type);
            const auto E=Expected[I]->AsObject();TestEqual(Name+TEXT(" source name"),SensorName,E->GetStringField(TEXT("name")));
            TestEqual(Name+TEXT(" exact source type token before alias translation"),Type,E->GetObjectField(TEXT("parsed_element"))->GetObjectField(TEXT("attributes"))->GetObjectField(TEXT("type"))->GetStringField(TEXT("value")));
            if(auto* Frame=R.Child(Sensors[I],"frame_id")){FString Value;R.Text(Frame,Value);TestEqual(Name+TEXT(" source frame text/entities"),Value,E->GetStringField(TEXT("frame_id")));}
            ++SourceSensors;
        }
    }
    TestEqual(TEXT("All source XML cases compared"),Cases,105);TestEqual(TEXT("All parsed source sensors compared"),SourceSensors,93);TestEqual(TEXT("Finite source rate values compared"),RateValues,8);TestEqual(TEXT("Explicit strict rate rejection cases"),StrictRateRejections,4);
    // This tests the shared lexical reader only. Sensor-specific defaults, aliases,
    // parameters, frame resolution and manager transactions require the importer.
    return true;
}
#endif
