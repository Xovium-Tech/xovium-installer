#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace xovium::optical_flow
{
// No Unreal/OpenCV types cross this boundary. The same implementation is tested
// with the engine's bundled OpenCV and the independent upstream reference runner.
struct Settings
{
    int width=64, height=64, features=20;
    float confidence=1.645f, focal_x=254.665f, focal_y=254.665f;
    double output_rate_hz=20;
    bool Validate(std::string& error) const;
};
struct Estimate
{
    std::int64_t start_time_us=0, time_us=0;
    float angular_x_rad=0, angular_y_rad=0;
    int quality=0, tracked_features=0, accepted_features=0;
    std::uint64_t frames=0, valid_frames=0;
};
enum class Result { Rejected, Warmup, Accumulating, Published };

class Tracker
{
public:
    Tracker();
    ~Tracker();
    Tracker(const Tracker&)=delete;
    Tracker& operator=(const Tracker&)=delete;
    // Validation precedes replacement. An accepted configuration starts a new
    // image interval, while a rejected edit leaves the entire history intact.
    bool Configure(const Settings& settings,std::string& error);
    void Reset();
    Result Process(const std::uint8_t* mono,std::size_t bytes,std::int64_t time_us,
                   Estimate& estimate,std::string& error);
private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
}
