// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include <osg/Camera>
#include <simgear/props/props.hxx>

namespace flightgear {
// Attach only to the final scene camera of a render-to-texture pipeline.
void installGstCameraCapture(osg::Camera* camera, const SGPropertyNode* settings,
                             const std::string& name);
}
