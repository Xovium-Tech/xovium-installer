/****************************************************************************
 *
 *   Copyright (c) 2017 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/****************************************************************************
 *
 *   Copyright (c) 2016 AIT, ETH Zurich. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name AIT nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/
// Modified for Xovium: instance-owned mono tracking, finite bounded inputs,
// 64-bit simulation timestamps, inclusive output deadlines, zero-variance
// confidence filtering, exception diagnostics, and explicit interval metadata.
// Reference commits and deliberate deviations: Documentation/OpticalFlow.rst.
#include "OpticalFlowTracker.h"
#include <algorithm>
#include <cmath>
#include <vector>
#if defined(WITH_OPENCV)
#include "CoreMinimal.h"
#include "PreOpenCVHeaders.h"
#endif
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/video/tracking.hpp>
#if defined(WITH_OPENCV)
#include "PostOpenCVHeaders.h"
#endif

namespace xovium::optical_flow
{
bool Settings::Validate(std::string& error) const
{
    error.clear();
    if(width<32||height<32||width>512||height>512||width%4||height%4)
        error="Optical flow requires 32..512 pixels per side, in multiples of four.";
    else if(features<1||features>100||!std::isfinite(confidence)||confidence<=0||confidence>10)
        error="Optical flow requires 1..100 features and a confidence multiplier in (0,10].";
    else if(!std::isfinite(focal_x)||!std::isfinite(focal_y)||focal_x<=0||focal_y<=0)
        error="Optical flow focal lengths must be finite and positive.";
    else if(!std::isfinite(output_rate_hz)||output_rate_hz<.01||output_rate_hz>250)
        error="Optical flow output rate must be between 0.01 and 250 Hz.";
    return error.empty();
}
struct Tracker::Impl
{
    Settings settings;
    cv::Mat previous_image;
    std::vector<cv::Point2f> previous_corners, previous_features;
    std::vector<int> status;
    std::vector<unsigned char> previous_status;
    std::int64_t last_time=-1, interval_start=0, schedule_origin=0;
    double next_offset_us=0;
    float sum_x=0, sum_y=0;
    std::uint64_t sum_quality=0, frames=0, valid_frames=0;

    void InitializePoints(const cv::Mat& image,std::vector<cv::Point2f>& features)
    {
        const auto needed=std::count(status.begin(),status.end(),2);
        if(!needed)return;
        const int bin_width=image.cols/4,bin_height=image.rows/4;
        const int per_bin=(int(status.size())-1)/16+1;
        int counts[4][4]{};
        for(std::size_t i=0;i<previous_corners.size();++i)if(status[i]==1)
        {
            const int x=int(previous_corners[i].x)/bin_width,y=int(previous_corners[i].y)/bin_height;
            if(x>=0&&x<4&&y>=0&&y<4)++counts[x][y];
        }
        int distance=bin_width/per_bin;
        std::vector<cv::KeyPoint> good,unused;
        auto order=[](const cv::KeyPoint& a,const cv::KeyPoint& b){return a.response>b.response;};
        auto far_from_old=[&](const cv::Point2f& point,int d)
        {
            for(std::size_t j=0;j<previous_corners.size();++j)
                if(previous_status[j]&&std::abs(int(previous_corners[j].x)-int(point.x))<d&&std::abs(int(previous_corners[j].y)-int(point.y))<d)return false;
            return true;
        };
        auto far_from_new=[](const cv::Point2f& point,const std::vector<cv::KeyPoint>& points,int d)
        {
            for(const auto& existing:points)
                if(std::abs(int(existing.pt.x)-int(point.x))<d&&std::abs(int(existing.pt.y)-int(point.y))<d)return false;
            return true;
        };
        for(int x=0;x<4;++x)for(int y=0;y<4;++y)
        {
            const int required=std::max(0,per_bin-counts[x][y]);
            if(!required)continue;
            std::vector<cv::KeyPoint> candidates,bin;
            cv::FAST(image(cv::Rect(x*bin_width,y*bin_height,bin_width,bin_height)),candidates,10);
            std::sort(candidates.begin(),candidates.end(),order);
            for(auto& point:candidates){point.pt.x+=x*bin_width;point.pt.y+=y*bin_height;}
            std::size_t index=0;
            for(;index<candidates.size();++index)
            {
                if(far_from_old(candidates[index].pt,distance)&&far_from_new(candidates[index].pt,bin,distance))
                {
                    bin.push_back(candidates[index]);
                    if(int(bin.size())==required)break;
                }
                else unused.push_back(candidates[index]);
            }
            good.insert(good.end(),bin.begin(),bin.end());
            // Retain the reference's candidate ordering (including the last
            // selected candidate); the distance test eliminates duplicates.
            if(index+1<candidates.size())unused.insert(unused.end(),candidates.begin()+index,candidates.end());
        }
        if(good.size()>std::size_t(needed))
        {
            const int step=int(needed)/int(good.size()-needed)+2;
            std::vector<cv::KeyPoint> shortened;
            for(std::size_t i=0;i<good.size();++i)if(i%step)shortened.push_back(good[i]);
            good=std::move(shortened);
        }
        if(good.size()<std::size_t(needed))
        {
            std::sort(unused.begin(),unused.end(),order);distance/=2;
            for(const auto& point:unused)
                if(far_from_old(point.pt,distance)&&far_from_new(point.pt,good,distance))
                {
                    good.push_back(point);if(good.size()==std::size_t(needed))break;
                }
        }
        previous_corners.resize(status.size());
        std::size_t index=0;
        for(std::size_t i=0;i<status.size();++i)if(status[i]==2)
        {
            if(index<good.size())
            {previous_corners[i]=features[i]=good[index++].pt;previous_status[i]=1;}
            else status[i]=0;
        }
    }
    void Track(const cv::Mat& image,std::vector<cv::Point2f>& features)
    {
        features.assign(status.size(),cv::Point2f(-100,-100));
        previous_status.resize(status.size());
        for(std::size_t i=0;i<status.size();++i)previous_status[i]=status[i]==1;
        if(!previous_image.empty()&&!previous_corners.empty())
        {
            std::vector<cv::Point2f> current;
            std::vector<unsigned char> tracked;
            std::vector<float> error;
            cv::calcOpticalFlowPyrLK(previous_image,image,previous_corners,current,tracked,error,cv::Size(9,9),3);
            previous_corners=std::move(current);
            for(std::size_t i=0;i<previous_corners.size();++i)
            {
                previous_status[i]=previous_status[i]&&tracked[i];
                if(previous_status[i])
                {
                    const auto& point=previous_corners[i];
                    if(!std::isfinite(point.x)||!std::isfinite(point.y)||point.x<0||point.x>=image.cols||point.y<0||point.y>=image.rows)
                        status[i]=0;
                    else {features[i]=point;status[i]=1;}
                }
                else if(status[i]==1)status[i]=0;
            }
        }
        image.copyTo(previous_image);
        InitializePoints(image,features);
    }
    Result Process(const std::uint8_t* mono,std::int64_t time,Estimate& out)
    {
        if(status.empty())status.assign(settings.features,2);
        // OpenCV does not mutate the input. Own the previous image before return.
        const cv::Mat image(settings.height,settings.width,CV_8UC1,const_cast<std::uint8_t*>(mono));
        std::vector<cv::Point2f> current;
        Track(image,current);
        int count=0;float x=0,y=0,sx=0,sy=0;
        if(!previous_features.empty())
        {
            for(std::size_t i=0;i<status.size();++i)if(status[i]==1)
            {x+=current[i].x-previous_features[i].x;y+=current[i].y-previous_features[i].y;++count;}
            if(count)
            {
                x/=count;y/=count;
                for(std::size_t i=0;i<status.size();++i)if(status[i]==1)
                {sx+=std::pow(current[i].x-previous_features[i].x-x,2);sy+=std::pow(current[i].y-previous_features[i].y-y,2);}
                sx=std::sqrt(sx/count);sy=std::sqrt(sy/count);
            }
        }
        out.tracked_features=count;
        if(count)
        {
            float sum_dx=0,sum_dy=0;count=0;
            auto inside=[&](float delta,float sigma)
            {return sigma==0?std::abs(delta)<=1.e-6f:std::abs(delta)<sigma*settings.confidence;};
            for(std::size_t i=0;i<status.size();++i)if(status[i]==1)
            {
                const float dx=current[i].x-previous_features[i].x,dy=current[i].y-previous_features[i].y;
                if(inside(dx-x,sx)&&inside(dy-y,sy)){sum_dx+=dx;sum_dy+=dy;++count;}
                else status[i]=0;
            }
            if(count){x=sum_dx/count;y=sum_dy/count;}
        }
        previous_features=std::move(current);
        for(auto& value:status){if(value==2)value=1;else if(value==0)value=2;}
        out.accepted_features=count;
        const int quality=int(std::round(255.0*count/status.size()));
        if(last_time<0)
        {schedule_origin=interval_start=last_time=time;next_offset_us=1.e6/settings.output_rate_hz;return Result::Warmup;}
        last_time=time;++frames;
        if(quality>0){sum_x+=x;sum_y+=y;sum_quality+=quality;++valid_frames;}
        const double elapsed=double(time-schedule_origin),period=1.e6/settings.output_rate_hz;
        if(elapsed+1.e-6<next_offset_us)return Result::Accumulating;
        next_offset_us=(std::floor((elapsed+1.e-6)/period)+1)*period;
        out.start_time_us=interval_start;out.time_us=time;
        out.angular_x_rad=std::atan2(sum_x,settings.focal_x);out.angular_y_rad=std::atan2(sum_y,settings.focal_y);
        out.quality=valid_frames?int(sum_quality/valid_frames):0;
        out.frames=frames;out.valid_frames=valid_frames;
        sum_x=sum_y=0;sum_quality=frames=valid_frames=0;interval_start=time;
        return Result::Published;
    }
};
Tracker::Tracker():impl(new Impl){}
Tracker::~Tracker()=default;
bool Tracker::Configure(const Settings& settings,std::string& error)
{
    if(!settings.Validate(error))return false;
    auto next=std::make_unique<Impl>();next->settings=settings;impl=std::move(next);return true;
}
void Tracker::Reset(){const auto settings=impl->settings;impl=std::make_unique<Impl>();impl->settings=settings;}
Result Tracker::Process(const std::uint8_t* mono,std::size_t bytes,std::int64_t time,Estimate& out,std::string& error)
{
    out={};error.clear();
    if(!mono||bytes!=std::size_t(impl->settings.width)*impl->settings.height||time<0||time<=impl->last_time)
    {error="Optical flow requires a complete Mono8 image and a strictly increasing nonnegative capture timestamp.";return Result::Rejected;}
    try{return impl->Process(mono,time,out);}
    catch(const cv::Exception& e){error=std::string("OpenCV optical flow failed; tracking history reset: ")+e.what();Reset();return Result::Rejected;}
}
}
