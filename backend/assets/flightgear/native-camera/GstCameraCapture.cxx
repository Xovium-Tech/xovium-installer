// SPDX-License-Identifier: GPL-2.0-or-later
// GT camera export for FlightGear 2020.3's classical renderer.
#include "GstCameraCapture.hxx"

#include <gst/app/gstappsrc.h>
#include <gst/gst.h>
#include <osg/GL>
#include <osg/RenderInfo>
#include <osg/Texture>
#include <osg/State>
#include <simgear/debug/logstream.hxx>

#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace flightgear {
namespace {
class GstCameraCapture final : public osg::Camera::DrawCallback {
public:
    GstCameraCapture(const SGPropertyNode* settings, const std::string& name,
                     int width, int height)
        : _name(name), _width(width), _height(height),
          _fps(settings->getIntValue("fps", 30)),
          _frameBytes(static_cast<guint64>(width) * height * 3)
    {
        if (width <= 0 || height <= 0 || width > 8192 || height > 8192 || width % 4 || height % 2 ||
            _fps < 1 || _fps > 120)
            throw std::runtime_error("Invalid GT camera dimensions or fps");
        static std::once_flag once;
        std::call_once(once, [] {
            GError* error = nullptr;
            if (!gst_init_check(nullptr, nullptr, &error)) {
                std::string message = error ? error->message : "gst_init_check failed";
                if (error) g_error_free(error);
                throw std::runtime_error(message);
            }
        });

        std::string output = settings->getStringValue("pipeline");
        if (output.empty()) {
            const int port = settings->getIntValue("udp-port", 5606);
            const int bitrate = settings->getIntValue("bitrate-kbps", 4000);
            if (port < 1 || port > 65535 || bitrate < 1 || bitrate > 100000)
                throw std::runtime_error("Invalid GT camera UDP port or bitrate");
            gchar* host = g_strescape(settings->getStringValue("udp-host", "127.0.0.1"), nullptr);
            std::ostringstream s;
            s << "videoconvert ! video/x-raw,format=I420 ! "
              << "x264enc tune=zerolatency speed-preset=superfast bitrate=" << bitrate
              << " key-int-max=" << _fps << " ! rtph264pay config-interval=1 pt=96 ! "
              << "udpsink host=\"" << host << "\" port=" << port << " sync=false async=false";
            g_free(host);
            output = s.str();
        }
        std::ostringstream pipeline;
        pipeline << "appsrc name=gt_camera_source is-live=true format=time "
                 << "do-timestamp=true block=false emit-signals=false max-bytes="
                 << _frameBytes * 2
                 << " ! queue leaky=downstream max-size-buffers=2 max-size-bytes=0 max-size-time=0 ! "
                 << output;
        GError* error = nullptr;
        _pipeline = gst_parse_launch(pipeline.str().c_str(), &error);
        if (error || !_pipeline) {
            std::string message = error ? error->message : "Empty GStreamer pipeline";
            if (error) g_error_free(error);
            if (_pipeline) gst_object_unref(_pipeline);
            _pipeline = nullptr;
            throw std::runtime_error(message);
        }
        _source = gst_bin_get_by_name(GST_BIN(_pipeline), "gt_camera_source");
        _bus = gst_element_get_bus(_pipeline);
        GstCaps* caps = gst_caps_new_simple("video/x-raw",
            "format", G_TYPE_STRING, "RGB", "width", G_TYPE_INT, width,
            "height", G_TYPE_INT, height, "framerate", GST_TYPE_FRACTION, _fps, 1, nullptr);
        gst_app_src_set_caps(GST_APP_SRC(_source), caps);
        gst_caps_unref(caps);
        _pixels.resize(_frameBytes);
        if (gst_element_set_state(_pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
            close();
            throw std::runtime_error("Cannot start GT camera GStreamer pipeline");
        }
        SG_LOG(SG_VIEW, SG_ALERT, "GT camera " << _name << ": " << width << 'x' << height
               << " RGB, target " << _fps << " fps; " << output);
    }

    ~GstCameraCapture() override { close(); }

    void operator()(osg::RenderInfo& info) const override
    {
        if (_failed) return;
        GstMessage* message = gst_bus_pop_filtered(_bus,
            static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
        if (message) {
            if (GST_MESSAGE_TYPE(message) == GST_MESSAGE_ERROR) {
                GError* error = nullptr; gchar* debug = nullptr;
                gst_message_parse_error(message, &error, &debug);
                SG_LOG(SG_VIEW, SG_ALERT, "GT camera " << _name << " stopped: " << error->message);
                g_error_free(error); g_free(debug);
            } else {
                SG_LOG(SG_VIEW, SG_ALERT, "GT camera " << _name << " reached end of stream");
            }
            gst_message_unref(message);
            _failed = true;
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (_next.time_since_epoch().count() && now < _next) return;
        // Advance the scheduled capture time, avoiding a 30 -> 20 fps beat at 60 Hz.
        const auto period = std::chrono::nanoseconds(1000000000LL / _fps);
        if (!_next.time_since_epoch().count() || now - _next > period * 2) _next = now;
        _next += period;

        guint64 queued = 0;
        g_object_get(_source, "current-level-bytes", &queued, nullptr);
        if (queued >= _frameBytes * 2) { ++_dropped; return; }
        const auto* viewport = info.getCurrentCamera()->getViewport();
        if (!viewport || viewport->width() != _width || viewport->height() != _height) {
            SG_LOG(SG_VIEW, SG_ALERT, "GT camera " << _name << ": viewport changed; fixed-size stream stopped");
            _failed = true;
            return;
        }
        // OSG restores the framebuffer before post-draw callbacks. Read the
        // named offscreen texture, never the window's current framebuffer.
        const auto& attachments = info.getCurrentCamera()->getBufferAttachmentMap();
        const auto attachment = attachments.find(osg::Camera::COLOR_BUFFER);
        if (attachment == attachments.end() || !attachment->second._texture) return;
        osg::Texture* texture = attachment->second._texture.get();
        osg::Texture::TextureObject* object = texture->getTextureObject(info.getState()->getContextID());
        if (!object) return; // Texture may not exist during initial splash frames.
        GLint alignment, rowLength, skipRows, skipPixels, previousTexture;
        glGetIntegerv(GL_PACK_ALIGNMENT, &alignment);
        glGetIntegerv(GL_PACK_ROW_LENGTH, &rowLength);
        glGetIntegerv(GL_PACK_SKIP_ROWS, &skipRows);
        glGetIntegerv(GL_PACK_SKIP_PIXELS, &skipPixels);
        glGetIntegerv(GL_TEXTURE_BINDING_RECTANGLE, &previousTexture);
        glBindTexture(GL_TEXTURE_RECTANGLE, object->id());
        GLint textureWidth = 0, textureHeight = 0;
        glGetTexLevelParameteriv(GL_TEXTURE_RECTANGLE, 0, GL_TEXTURE_WIDTH, &textureWidth);
        glGetTexLevelParameteriv(GL_TEXTURE_RECTANGLE, 0, GL_TEXTURE_HEIGHT, &textureHeight);
        if (textureWidth != _width || textureHeight != _height) {
            glBindTexture(GL_TEXTURE_RECTANGLE, previousTexture);
            SG_LOG(SG_VIEW, SG_ALERT, "GT camera " << _name << ": texture dimensions changed; stream stopped");
            _failed = true;
            return;
        }
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glPixelStorei(GL_PACK_ROW_LENGTH, 0);
        glPixelStorei(GL_PACK_SKIP_ROWS, 0);
        glPixelStorei(GL_PACK_SKIP_PIXELS, 0);
        glGetTexImage(GL_TEXTURE_RECTANGLE, 0, GL_RGB, GL_UNSIGNED_BYTE, _pixels.data());
        glBindTexture(GL_TEXTURE_RECTANGLE, previousTexture);
        glPixelStorei(GL_PACK_ALIGNMENT, alignment);
        glPixelStorei(GL_PACK_ROW_LENGTH, rowLength);
        glPixelStorei(GL_PACK_SKIP_ROWS, skipRows);
        glPixelStorei(GL_PACK_SKIP_PIXELS, skipPixels);

        GstBuffer* buffer = gst_buffer_new_allocate(nullptr, _frameBytes, nullptr);
        GstMapInfo map;
        if (!buffer || !gst_buffer_map(buffer, &map, GST_MAP_WRITE)) {
            if (buffer) gst_buffer_unref(buffer);
            ++_dropped;
            return;
        }
        // OpenGL's origin is bottom-left; consumers expect top-left packed RGB.
        const size_t stride = static_cast<size_t>(_width) * 3;
        for (int y = 0; y < _height; ++y)
            std::memcpy(map.data + y * stride, _pixels.data() + (_height - y - 1) * stride, stride);
        gst_buffer_unmap(buffer, &map);
        GST_BUFFER_DURATION(buffer) = GST_SECOND / _fps;
        GST_BUFFER_OFFSET(buffer) = _pushed;
        const GstFlowReturn result = gst_app_src_push_buffer(GST_APP_SRC(_source), buffer);
        if (result != GST_FLOW_OK) {
            SG_LOG(SG_VIEW, SG_ALERT, "GT camera " << _name << ": push-buffer returned " << result);
            _failed = true;
            return;
        }
        ++_pushed;
        if (!_lastReport.time_since_epoch().count()) _lastReport = now;
        if (now - _lastReport >= std::chrono::seconds(5)) {
            SG_LOG(SG_VIEW, SG_ALERT, "GT camera " << _name << ": pushed=" << _pushed
                   << " backpressure-dropped=" << _dropped);
            _lastReport = now;
        }
    }
private:
    void close()
    {
        if (_pipeline) gst_element_set_state(_pipeline, GST_STATE_NULL);
        if (_bus) gst_object_unref(_bus);
        if (_source) gst_object_unref(_source);
        if (_pipeline) gst_object_unref(_pipeline);
        _pipeline = nullptr; _source = nullptr; _bus = nullptr;
    }
    std::string _name;
    int _width, _height, _fps;
    guint64 _frameBytes;
    GstElement* _pipeline = nullptr;
    GstElement* _source = nullptr;
    GstBus* _bus = nullptr;
    mutable std::vector<unsigned char> _pixels;
    mutable std::chrono::steady_clock::time_point _next{}, _lastReport{};
    mutable guint64 _pushed = 0, _dropped = 0;
    mutable bool _failed = false;
};
}

void installGstCameraCapture(osg::Camera* camera, const SGPropertyNode* settings,
                             const std::string& name)
{
    if (!settings || !settings->getBoolValue("enabled", false)) return;
    if (camera->getRenderTargetImplementation() != osg::Camera::FRAME_BUFFER_OBJECT)
        throw std::runtime_error("GT streaming requires a camera <texture> render target");
    const auto* viewport = camera->getViewport();
    camera->addPostDrawCallback(new GstCameraCapture(settings, name,
        static_cast<int>(viewport->width()), static_cast<int>(viewport->height())));
}
}
