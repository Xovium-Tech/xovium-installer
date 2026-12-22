// SPDX-License-Identifier: GPL-2.0-or-later
#include "AircraftCamera.hxx"

#include <Main/globals.hxx>
#include <simgear/math/SGMath.hxx>
#include <simgear/scene/util/OsgMath.hxx>
#include <osg/Camera>
#include <osg/NodeCallback>
#include <osgUtil/CullVisitor>

namespace flightgear {
osg::Matrixd aircraftCameraView()
{
    const SGGeod position = globals->get_aircraft_position();
    double heading, pitch, roll;
    globals->get_aircraft_orientation(heading, pitch, roll);
    const SGQuatd body = SGQuatd::fromLonLat(position) *
                        SGQuatd::fromYawPitchRollDeg(heading, pitch, roll);
    // Same body-to-OpenGL convention as View::recalcLookFrom, without any
    // user-view offsets, head tracking, chase position or view selection.
    const SGQuatd bodyToCamera(-0.5, -0.5, 0.5, 0.5);
    return osg::Matrixd::translate(-toOsg(SGVec3d::fromGeod(position))) *
           osg::Matrixd::rotate(toOsg(body * bodyToCamera).inverse());
}

namespace {
class AircraftCameraCullFilter : public osg::NodeCallback {
public:
    void operator()(osg::Node* node, osg::NodeVisitor* visitor) override
    {
        auto* cull = dynamic_cast<osgUtil::CullVisitor*>(visitor);
        bool sensor = false;
        if (cull && cull->getCurrentCamera() &&
            cull->getCurrentCamera()->getUserValue("gt-aircraft-camera", sensor) && sensor)
            return;
        traverse(node, visitor);
    }
};
}

void installAircraftCameraCullFilter(osg::Node* aircraftBranch)
{
    aircraftBranch->addCullCallback(new AircraftCameraCullFilter);
}
}
