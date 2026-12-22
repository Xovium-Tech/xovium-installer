// SPDX-License-Identifier: GPL-2.0-or-later
#ifndef FG_AIRCRAFT_CAMERA_HXX
#define FG_AIRCRAFT_CAMERA_HXX

#include <osg/Matrixd>
namespace osg { class Node; }
namespace flightgear {
// Aircraft origin and attitude, independent of the interactive user view.
osg::Matrixd aircraftCameraView();
// Keep cockpit/chase-view aircraft visibility changes out of sensor images.
void installAircraftCameraCullFilter(osg::Node* aircraftBranch);
}
#endif
