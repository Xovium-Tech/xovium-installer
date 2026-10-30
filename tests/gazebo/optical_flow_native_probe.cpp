#include "OpticalFlowTracker.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>
int main(int argc,char** argv)
{
    if(argc!=2)return 2;
    using namespace xovium::optical_flow;
    Tracker tracker;Settings settings;settings.output_rate_hz=100;std::string error;
    if(!tracker.Configure(settings,error))return 3;
    std::ifstream input(argv[1],std::ios::binary);std::vector<unsigned char> pixels(4096);
    int n=0;std::cout<<std::setprecision(17);
    while(input.read(reinterpret_cast<char*>(pixels.data()),pixels.size()))
    {
        Estimate result;auto status=tracker.Process(pixels.data(),pixels.size(),n++*10000,result,error);
        if(status==Result::Rejected){std::cerr<<error;return 4;}
        std::cout<<int(status)<<' '<<result.quality<<' '<<result.angular_x_rad<<' '<<result.angular_y_rad<<' '<<result.tracked_features<<' '<<result.accepted_features<<'\n';
    }
    return n==32?0:5;
}
