#!/usr/bin/env python3

from pathlib import Path
import shutil
import sys


def replace(path, before, after):
    text = path.read_text()
    if after in text:
        return
    if text.count(before) != 1:
        raise SystemExit(f"Unexpected source layout in {path}; refusing to patch")
    path.write_text(text.replace(before, after, 1))


def patch(fg, sg):
    here = Path(__file__).resolve().parent
    for source, version_file in ((fg, "flightgear-version"), (sg, "simgear-version")):
        if (source / version_file).read_text().strip() != "2020.3.18":
            raise SystemExit(f"Expected version 2020.3.18: {source}")
    replace(fg / "CMakeModules/GenerateBuildInfo.cmake",
            '                   -P ${CMAKE_SOURCE_DIR}/CMakeModules/buildId.cmake\n)',
            '                   -P ${CMAKE_SOURCE_DIR}/CMakeModules/buildId.cmake\n  VERBATIM\n)')
    replace(fg / "src/EmbeddedResources/CMakeLists.txt",
            '      fgrcc ${CMAKE_SOURCE_DIR}/src/EmbeddedResources/FlightGear-resources.xml\n)',
            '      fgrcc ${CMAKE_SOURCE_DIR}/src/EmbeddedResources/FlightGear-resources.xml\n    VERBATIM\n)')

    replace(sg / "simgear/scene/viewer/Compositor.hxx", "#include <unordered_map>",
            "#include <array>\n#include <unordered_map>")
    replace(fg / "CMakeLists.txt",
            'option(ENABLE_COMPOSITOR "Set to ON to enable the Compositor-based Viewer" OFF)',
            '''option(ENABLE_COMPOSITOR "Set to ON to enable the Compositor-based Viewer" OFF)
if(ENABLE_COMPOSITOR)
    message(FATAL_ERROR "GT camera export currently supports the 2020.3 classical renderer only")
endif()
find_package(PkgConfig REQUIRED)
pkg_check_modules(GT_GSTREAMER REQUIRED IMPORTED_TARGET gstreamer-app-1.0)''')
    replace(fg / "src/Main/CMakeLists.txt", 'setup_fgfs_libraries(fgfs)',
            'setup_fgfs_libraries(fgfs)\ntarget_link_libraries(fgfs PkgConfig::GT_GSTREAMER)')
    replace(fg / "src/Main/options.cxx",
            '    cout << "FlightGear version: " << FLIGHTGEAR_VERSION << endl;',
            '    cout << "FlightGear version: " << FLIGHTGEAR_VERSION << endl;\n'
            '    cout << "GT native camera export: 1 (offscreen RGB / GStreamer)" << endl;')
    replace(fg / "src/Viewer/CMakeLists.txt", 'set(SOURCES\n',
            'set(SOURCES\n\tGstCameraCapture.cxx\n')
    replace(fg / "src/Viewer/CameraGroup_legacy.cxx", '#include "CameraGroup.hxx"',
            '#include "CameraGroup.hxx"\n#include "GstCameraCapture.hxx"')
    replace(fg / "src/Viewer/CameraGroup_legacy.cxx",
            '    info->updateCameras();\n    // Distortion camera',
            '''    info->updateCameras();
    installGstCameraCapture(camera, cameraNode->getNode("stream"), info->name);
    // Distortion camera''')
    replace(fg / "src/Main/options.cxx",
            '    cout << "GT native camera export: 1 (offscreen RGB / GStreamer)" << endl;',
            '    cout << "GT native camera export: 1 (offscreen RGB / GStreamer)" << endl;\n'
            '    cout << "GT aircraft-relative cameras: 1" << endl;')
    replace(fg / "src/Viewer/CMakeLists.txt", '\tGstCameraCapture.cxx\n',
            '\tGstCameraCapture.cxx\n\tAircraftCamera.cxx\n')
    replace(fg / "src/Viewer/CameraGroup_legacy.cxx", '#include "GstCameraCapture.hxx"',
            '#include "GstCameraCapture.hxx"\n#include "AircraftCamera.hxx"')
    replace(fg / "src/Viewer/CameraGroup_legacy.hxx",
            '        ENABLE_MASTER_ZOOM = 0x40  /**< Can apply the zoom algorithm. */',
            '''        ENABLE_MASTER_ZOOM = 0x40, /**< Can apply the zoom algorithm. */
        VIEW_AIRCRAFT = 0x80      /**< Rigidly mounted to the aircraft, independent of user view. */''')
    replace(fg / "src/Viewer/CameraGroup_legacy.cxx",
            '    double masterZoomFactor = zoomFactor();',
            '    double masterZoomFactor = zoomFactor();\n'
            '    const Matrix aircraftView = aircraftCameraView();')
    replace(fg / "src/Viewer/CameraGroup_legacy.cxx",
            '''            } else if ((info->flags & VIEW_ABSOLUTE) != 0)
                viewMatrix = slave._viewOffset;''',
            '''            } else if ((info->flags & VIEW_AIRCRAFT) != 0)
                viewMatrix = aircraftView * slave._viewOffset;
            else if ((info->flags & VIEW_ABSOLUTE) != 0)
                viewMatrix = slave._viewOffset;''')
    replace(fg / "src/Viewer/CameraGroup_legacy.cxx",
            '''                    if ((info->flags & VIEW_ABSOLUTE) != 0)
                        viewMatrix = slave._viewOffset;''',
            '''                    if ((info->flags & VIEW_AIRCRAFT) != 0)
                        viewMatrix = aircraftView * slave._viewOffset;
                    else if ((info->flags & VIEW_ABSOLUTE) != 0)
                        viewMatrix = slave._viewOffset;''')
    replace(fg / "src/Viewer/CameraGroup_legacy.cxx",
            '        double z = viewNode->getDoubleValue("z", 0.0);',
            '''        double z = viewNode->getDoubleValue("z", 0.0);
        if (viewNode->getBoolValue("aircraft-relative", false)) {
            if (viewNode->getBoolValue("absolute", false))
                throw sg_exception("Camera view cannot be both aircraft-relative and absolute");
            cameraFlags |= VIEW_AIRCRAFT;
            // Body mounting offsets in metres, mapped into the existing
            // OpenGL view axes (right, up, back) before camera rotation.
            x += viewNode->getDoubleValue("right-m", 0.0);
            y -= viewNode->getDoubleValue("down-m", 0.0);
            z -= viewNode->getDoubleValue("forward-m", 0.0);
        }''')
    replace(fg / "src/Viewer/CameraGroup_legacy.cxx",
            '    const SGPropertyNode* textureNode = cameraNode->getNode("texture");',
            '''    if (cameraFlags & VIEW_AIRCRAFT) {
        if (!cameraNode->hasChild("frustum") && !cameraNode->hasChild("perspective"))
            throw sg_exception("Aircraft camera requires its own frustum or perspective");
        cameraFlags &= ~ENABLE_MASTER_ZOOM;
    }
    const SGPropertyNode* textureNode = cameraNode->getNode("texture");''')
    replace(fg / "src/Viewer/CameraGroup_legacy.cxx",
            '    info->name = cameraNode->getStringValue("name");',
            '''    info->name = cameraNode->getStringValue("name");
    if (cameraFlags & VIEW_AIRCRAFT) {
        // Apply to both near and far passes. The aircraft branch cull filter
        // keeps cockpit/chase visibility changes out of sensor images.
        for (const auto& entry : info->cameras)
            entry.second.camera->setUserValue("gt-aircraft-camera", true);
        SG_LOG(SG_VIEW, SG_ALERT, "GT camera " << info->name << ": aircraft-relative mount");
    }''')
    replace(fg / "src/Scenery/scenery.cxx", '#include "scenery.hxx"',
            '#include "scenery.hxx"\n#include <Viewer/AircraftCamera.hxx>')
    replace(fg / "src/Scenery/scenery.cxx", '    aircraft_branch->setName( "Aircraft" );',
            '    aircraft_branch->setName( "Aircraft" );\n'
            '    flightgear::installAircraftCameraCullFilter(aircraft_branch.get());')
    for name in ("GstCameraCapture.cxx", "GstCameraCapture.hxx", "AircraftCamera.cxx", "AircraftCamera.hxx"):
        shutil.copy2(here / name, fg / "src/Viewer" / name)
    print("GT native camera integration applied to FlightGear 2020.3.18")


if __name__ == "__main__":
    patch(Path(sys.argv[1]), Path(sys.argv[2]))
