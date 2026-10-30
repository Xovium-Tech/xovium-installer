// Execute unmodified PX4 OpticalFlow and AIT KLT sources. Image scenarios are
// deterministic test inputs; expected flow is produced by upstream calcFlow.
#include "flow_opencv.hpp"
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <cstdint>
int main(int argc,char** argv)
{
    if(argc!=4)throw std::runtime_error("usage: reference scenario output.json images.bin");
    const std::string scenario=argv[1];
    constexpr int width=64,height=64,frames=32;
    cv::Mat texture(128,128,CV_8UC1);
    std::uint32_t seed=0x902fc001;
    for(int y=0;y<texture.rows;++y)for(int x=0;x<texture.cols;++x)
    {seed^=seed<<13;seed^=seed>>17;seed^=seed<<5;texture.at<unsigned char>(y,x)=32+(seed%192);}
    // Avoid aliasing making the physical image sequence arbitrarily discontinuous.
    cv::GaussianBlur(texture,texture,cv::Size(3,3),.6);
    OpticalFlowOpenCV tracker(254.665f,254.665f,0,width,height);
    std::ofstream output(argv[2]),images(argv[3],std::ios::binary);
    output<<std::setprecision(17)<<"{\"name\":"<<std::quoted(scenario)<<",\"opencv\":"<<std::quoted(CV_VERSION)<<",\"width\":64,\"height\":64,\"focal_x\":254.665,\"focal_y\":254.665,\"frames\":[";
    for(int n=0;n<frames;++n)
    {
        double dx=0,dy=0,angle=0,scale=1;
        if(scenario=="translation"){dx=.35*n;dy=.21*n;}
        else if(scenario=="negative"){dx=-.45*n;dy=.18*n;}
        else if(scenario=="rotation")angle=.6*n;
        else if(scenario=="affine"){dx=.1*n;dy=-.2*n;angle=.3*n;scale=1+.003*n;}
        else if(scenario=="occlusion"){dx=.3*n;dy=.2*n;}
        else if(scenario=="lowcontrast"){dx=.3*n;dy=.2*n;}
        else if(scenario!="stationary"&&scenario!="blank")throw std::runtime_error("unknown scenario");
        auto transform=cv::getRotationMatrix2D(cv::Point2f(64,64),angle,scale);
        transform.at<double>(0,2)+=dx-32;transform.at<double>(1,2)+=dy-32;
        cv::Mat frame;cv::warpAffine(texture,frame,transform,cv::Size(width,height),cv::INTER_LINEAR,cv::BORDER_REFLECT_101);
        if(scenario=="blank")frame.setTo(128);
        if(scenario=="lowcontrast")frame.convertTo(frame,CV_8UC1,.03,120);
        if(scenario=="occlusion"&&n>=10&&n<20)frame(cv::Rect(0,0,40,64)).setTo(0);
        images.write(reinterpret_cast<const char*>(frame.data),width*height);
        const std::uint32_t time=n*10000;
        int dt=0;float x=0,y=0;const int quality=tracker.calcFlow(frame.data,time,dt,x,y);
        if(n)output<<',';
        output<<"{\"time_us\":"<<time<<",\"dt_us\":"<<dt<<",\"quality\":"<<quality<<",\"x_rad\":"<<x<<",\"y_rad\":"<<y<<"}";
    }
    output<<"]}\n";
}
