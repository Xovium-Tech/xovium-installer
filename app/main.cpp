#include "raylib.h"
#include "rlImGui.h"
#include "imgui.h"
#include "process.hpp"
#include "auth.hpp"
#include "battery.hpp"
#include "requirements.hpp"
#include "px4_versions.hpp"
#include "model_info.hpp"
#include "imgui_internal.h"
namespace ImStb {
#include "imstb_textedit.h"
}
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>
namespace fs = std::filesystem;
namespace ui = ImGui;
static const ImVec4 accent{0.34f, 0.69f, 0.97f, 1};
static const ImVec4 muted{0.57f, 0.63f, 0.72f, 1};
static const ImVec4 green{0.44f, 0.83f, 0.64f, 1};
static const ImVec4 amber{1.f, 0.72f, 0.40f, 1};
static ImFont *bodyFont = nullptr, *titleFont = nullptr;
static const char* apModels[] = {"Cessna airplane (ArduPlane)", "R1 skid-steer (Rover)", "Iris quad X (ArduCopter)"};
static const char* apKeys[] = {"cessna", "rover", "iris"};
static const char* gpsModes[] = {"off", "normal", "excellent", "poor", "denied", "none", "spoofing"};
static const char* gpsLabels[] = {"Stock GPS", "Normal", "Excellent", "Poor", "No fix", "Disconnected", "Spoofing"};
static const char* sharedWorlds[] = {"Baylands", "Dynamic terrain"};
static const char* sharedWorldIds[] = {"baylands", "dynamic"};
static const char* sceneModes[] = {"Zurich test area · measured LiDAR", "Shared location · worldwide buildings",
                                   "Shared location · Swiss LiDAR"};
static const char* sceneIds[] = {"zurich", "worldwide", "swiss"};
static const char* sharedModels[] = {"Cessna airplane", "R1 rover", "Own model..."};
static const char* sharedModelIds[] = {"rc_cessna", "r1_rover", "custom"};
static const char* modelAdapters[] = {"Aircraft (Cessna adapter)", "Rover (R1 adapter)"};
static const char* simNames[] = {"Gazebo Jetty", "Gazebo Harmonic", "FlightGear", "Isaac Sim (PhysX)", "Lightweight simulation", "Unreal Engine"};
struct SharedSelection {
    int world = 0, model = 0, baseModel = 0;
    std::array<char, 4096> modelPath{};
    int adapter() const { return model == 2 ? baseModel : model; }
};

static const char* qgcVersions[] = {"5.0.8", "5.0.7", "5.0.6"};
static const char* qgcVersionLabels[] = {"5.0.8 (kit-tested default)", "5.0.7", "5.0.6"};
static const char* routerKeys[] = {"px4_source", "qgc", "primary_app", "primary_app_commands",
    "secondary_app_1", "secondary_app_1_commands", "secondary_app_2", "secondary_app_2_commands",
    "secondary_app_3", "secondary_app_3_commands", "tcp"};
static const char* routerRoles[] = {"PX4 input (UDP)", "QGC (UDP)", "Primary app telemetry", "Primary app commands",
    "App 2 telemetry", "App 2 commands", "App 3 telemetry", "App 3 commands", "App 4 telemetry", "App 4 commands", "TCP clients"};
static const char* routerDirections[] = {"PX4 sends here; router listens.", "Router sends here; QGC listens and replies.",
    "Router sends here; application listens.", "Application sends commands here; router listens.",
    "Router sends here; application listens.", "Application sends commands here; router listens.",
    "Router sends here; application listens.", "Application sends commands here; router listens.",
    "Router sends here; application listens.", "Application sends commands here; router listens.",
    "Router listens for TCP clients. Set 0 to disable."};
using RouterPorts = std::array<int, 11>;
static const RouterPorts defaultRouterPorts{14550, 14552, 14540, 14580, 14541, 14581, 14542, 14582, 14543, 14583, 5760};
std::string routerError(const RouterPorts& ports) {
    for (size_t i = 0; i < ports.size(); ++i) {
        int port = ports[i];
        if ((port < 1024 || port > 65535) && !(i == 10 && port == 0)) return "Use ports 1024..65535, or 0 to disable TCP.";
        if (i < 10) {
            for (int base : {18570, 14280, 13030, 19450}) if (port >= base && port <= base + 254) return "A UDP port overlaps a PX4 local socket range.";
            for (size_t j = 0; j < i; ++j) if (port == ports[j]) return "Each UDP role needs a different port.";
        }
    }
    return {};
}

struct Selection {
    bool autopilot = false, sitl = false;
    bool ardupilot = false, apHarmonic = false, apJetty = false;
    int apModel = 0;
    bool jetty = true, harmonic = false, sih = false, flightgear = false, unreal = false;
    bool isaacPhysx = false, qgc = true, router = false, ros = false;
    bool license = false, catapult = false, apCatapult = false;
    bool clouds = false;
    int cloudBase = 320, cloudHeight = 360, cloudQuality = 0;
    const char* cloudPreset() const { return cloudQuality ? "lite" : "balanced"; }
    bool cloudTarget() const { return ardupilot ? apJetty || apHarmonic : gazebo() || flightgear || isaac() || unreal; }
    std::string cloudSummary() const {
        return clouds ? std::string(cloudPreset()) + " | base " + std::to_string(cloudBase)
                        + " m | thickness " + std::to_string(cloudHeight) + " m" : "Disabled";
    }
    BatterySettings battery;
    bool openScene = false;
    int sceneMode = 0;
    bool sceneEnabled() const { return unreal && shared.world == 1 && openScene; }
    const char* sceneId() const { return sceneEnabled() ? sceneIds[sceneMode] : "off"; }
    bool hasEngine() const {
        std::error_code ec;
        return prefix[0] && fs::is_regular_file(fs::path(prefix.data()) /
            "simulation/unreal-engine/engine/Engine/Binaries/Linux/UnrealEditor", ec);
    }
    int qgcVersion = 0, px4Version = 0;
    RouterPorts routerPorts = defaultRouterPorts;
    int backend = 0, seed = 42, jobs = 4;
    int gazeboCamera = 0;
    int gps = 0, apGps = 0;
    bool gpsSupported() const { return ardupilot || std::string(px4().version).rfind("1.16.", 0) == 0; }
    int gpsMode() const { return ardupilot ? apGps : gpsSupported() ? gps : 0; }
    bool wetCover = false;
    const char* cameraMode() const {
        return gazebo() && gazeboCamera == 1 ? (wetCover ? "realistic-rain" : "realistic") : "enhanced";
    }
    std::array<char, 4096> prefix{}, archive{};
    SharedSelection shared;
    bool selected(int i) const {
        return i == 0 ? jetty : i == 1 ? harmonic : i == 2 ? flightgear :
               i == 3 ? isaacPhysx : i == 4 ? sih : unreal;
    }
    const Px4Release& px4() const { return px4Releases[px4Version]; }
    void selectPx4(int version) {
        px4Version = version;
        if (!px4().jetty && jetty) { jetty = false; harmonic = true; backend = 1; }
        if (!px4().nativeBridges) { flightgear = false; unreal = false; isaacPhysx = false; }
    }
    bool gazebo() const { return jetty || harmonic; }
    bool isaac() const { return isaacPhysx; }
    bool any() const { return gazebo() || sih || flightgear || unreal || isaac(); }
    int diskBudgetGiB() const {
        if (ardupilot)
            return 10 + (apJetty ? simulatorRequirements[0].diskGiB : 0)
                   + (apHarmonic ? simulatorRequirements[1].diskGiB : 0) + (qgc ? 2 : 0) + (router ? 1 : 0) + (ros ? 2 : 0);
        int result = 10;
        for (int i = 0; i < 6; ++i) if (selected(i)) {
            result += simulatorRequirements[i].diskGiB;
        }
        if (any() && shared.world == 1) result += 10;
        if (sceneEnabled()) result += 3;
        if (qgc) result += 2;
        if (router) result += 1;
        if (ros) result += 2;
        return result;
    }
    std::string json() const {
        std::ostringstream out;
        if (ardupilot) out << "{\n\"schema\":1,\"autopilot\":\"ArduPilot\",\"mode\":\"SITL\",\n";
        else out << "{\n\"schema\":8,\"autopilot\":\"PX4\",\"mode\":\"SITL\",\n";
        auto flag = [&](const char* key, bool value) { out << jsonString(key) << ':' << (value ? "true" : "false") << ",\n"; };
        auto str = [&](const char* key, const std::string& value) { out << jsonString(key) << ':' << jsonString(value) << ",\n"; };
        if (ardupilot) {
            str("ardupilot_version", "4.6.3");
            str("ardupilot_model", apKeys[apModel]);
        } else str("px4_version", px4().version);
        str("qgc_version", qgcVersions[qgcVersion]);
        out << "\"router_ports\":{";
        for (size_t i = 0; i < routerPorts.size(); ++i) { if (i) out << ','; out << jsonString(routerKeys[i]) << ':' << routerPorts[i]; }
        out << "},\n";
        str("prefix", prefix.data());
        if (ardupilot ? apHarmonic || apJetty : gazebo()) str("gazebo_real_gps", gpsModes[gpsMode()]);
        if (cloudTarget()) {
            out << "\"clouds\":{\"enabled\":" << (clouds ? "true" : "false")
                << ",\"base_m\":" << cloudBase << ",\"thickness_m\":" << cloudHeight
                << ",\"quality\":" << jsonString(cloudPreset()) << "},\n";
        }
        if (ardupilot) {
            flag("jetty", apJetty); flag("harmonic", apHarmonic);
            flag("catapult", apCatapult);
            flag("qgc", qgc); flag("router", router); flag("ros", ros);
            out << "\"jobs\":" << jobs << "\n}\n";
            return out.str();
        }
        str("unreal_archive", archive.data());
        str("backend", backend == 0 ? "jetty" : "harmonic"); str("world", sharedWorldIds[shared.world]);
        str("gazebo_model", sharedModelIds[shared.adapter()]); str("flightgear_model", sharedModelIds[shared.adapter()]);
        out << "\"shared_selection\":{";
        str("world", sharedWorldIds[shared.world]); str("model", sharedModelIds[shared.model]);
        str("model_path", shared.model == 2 ? shared.modelPath.data() : "");
        out << "\"model_base\":" << jsonString(sharedModelIds[shared.adapter()]) << "},\n";
        flag("jetty", jetty); flag("harmonic", harmonic); flag("sih", sih); flag("flightgear", flightgear);
        flag("unreal", unreal); flag("isaac_sih", false); flag("isaac_physx", isaacPhysx);
        flag("qgc", qgc); flag("router", router); flag("ros", ros); flag("airspeed", false); flag("lidar", false);
        flag("camera", false); flag("license", license);
        str("gazebo_camera", cameraMode());
        flag("catapult", catapult);
        out << "\"battery\":" << battery.json(gazebo()) << ",\n";
        str("unreal_scene", sceneId());
        out << "\"seed\":" << seed << ",\"jobs\":" << jobs << "\n}\n";
        return out.str();
    }
};

enum class Job { None, Defaults, Preview, Install, RemovePreview, Remove };
struct App {
    fs::path kit, logPath;
    Selection s;
    Process worker, picker, modelInfo, modelEditor;
    std::array<ModelInfo, 2> models = emptyModelInfo();
    bool modelsLoaded = false, modelsRefreshPending = true, editorCloseRequested = false;
    std::string modelsPrefix, modelInfoPrefix, modelError, modelNotice, editingModelName;
    Authentication auth;
    PasswordBuffer password;
    uint64_t shownAuthRequest = 0;
    ImGuiID passwordWidget = 0;
    bool authVisible = false;
    Job job = Job::None;
    int step = 0, furthest = 0, pickerTarget = 0, selectionStep = 0;
    bool simulatorTabsInitialized = false, toolsEdited = false, sharedEdited = false, catapultEdited = false, apCatapultEdited = false;
    RouterPorts routerDraft = defaultRouterPorts;
    BatterySettings batteryDraft;
    bool batteryEdited = false;
    bool previewOk = false, removalReady = false, removeConfirmed = false;
    bool installedDynamic = false, unrealOnly = false;
    bool simTab = false, simOnly = false, simViewer = false;
    bool cloudsEdited = false, cloudsOnly = false, existingInstall = false;
    bool cameraEdited = false;
    bool gpsEdited = false, apGpsEdited = false;
    bool autoScroll = true, closeRequested = false, wrapLogs = true;
    bool prefixEdited = false, previewPending = false, resetLog = true;
    uint64_t logRevision = 0;
    float previousLogY = 0;
    std::string displayedLog;
    std::string error, defaultsPrefix, stage, reviewed, installedPx4;

    std::vector<std::string> command(const std::string& action) const {
        return {"python3", "-u", "-B", (kit / "backend/wizard.py").string(), action};
    }
    std::vector<std::string> simCommand(bool dry) const {
        std::vector<std::string> args{"python3", "-u", "-B", (kit / "backend/xovium_installer.py").string(),
                                      "--xovium-sim", "--px4-version", s.px4().version,
                                      "--prefix", s.prefix.data(), "--jobs", std::to_string(s.jobs)};
        if (simViewer) {
            args.push_back("--xovium-sim-unreal");
            if (!s.hasEngine() && s.archive[0]) args.push_back(s.archive.data());
        }
        if (dry) args.push_back("--dry-run");
        return args;
    }
    std::vector<std::string> sceneCommand(bool dry) const {
        std::vector<std::string> args{"python3", "-u", "-B", (kit / "backend/xovium_installer.py").string(),
                                      "--refresh-unreal", "--unreal-scene", s.sceneId(),
                                      "--prefix", s.prefix.data(), "--jobs", std::to_string(s.jobs)};
        if (dry) args.push_back("--dry-run");
        return args;
    }
    std::vector<std::string> cloudCommand(bool dry) const {
        std::vector<std::string> args{"python3", "-u", "-B", (kit / "backend/xovium_installer.py").string(),
                                      s.clouds ? "--clouds" : "--no-clouds", "--cloud-quality", s.cloudPreset(),
                                      "--cloud-base", std::to_string(s.cloudBase), "--cloud-height", std::to_string(s.cloudHeight),
                                      "--prefix", s.prefix.data(), "--jobs", std::to_string(s.jobs)};
        if (dry) args.push_back("--dry-run");
        return args;
    }
    std::string planKey() const {
        if (simOnly) {
            std::string key = "xovium-sim";
            for (const auto& arg : simCommand(false)) key += jsonString(arg);
            return key;
        }
        return (cloudsOnly ? "clouds:" : unrealOnly ? "scene:" : "install:") + s.json();
    }
    bool modelsBusy() const { return modelInfo.running() || modelEditor.running(); }
    void refreshModels() {
        modelsRefreshPending = true;
        if (worker.running() || picker.running() || modelsBusy()) return;
        auto args = command("--model-info");
        modelInfoPrefix = s.prefix.data();
        args.insert(args.end(), {"--prefix", modelInfoPrefix});
        modelsLoaded = false; modelsRefreshPending = false;
        if (!modelInfo.start(args, {}, true)) modelError = "Cannot read the model library: " + modelInfo.error;
    }
    void editWorld() {
        auto args = command("--edit-world");
        args.insert(args.end(), {"--prefix", std::string(s.prefix.data())});
        modelNotice.clear(); modelError.clear(); editingModelName = "SITL world";
        if (!modelEditor.start(args, {}, true)) modelError = "Cannot open World Editor. " + modelEditor.error;
        previewOk = false; removalReady = false; removeConfirmed = false;
    }
    void editModel(size_t index) {
        if (index >= models.size() || worker.running() || picker.running() || modelsBusy() ||
            !modelsLoaded || modelsPrefix != s.prefix.data() || !models[index].editable) return;
        auto args = command("--edit-model");
        args.insert(args.end(), {models[index].id, "--prefix", std::string(s.prefix.data())});
        modelError.clear(); modelNotice.clear();
        if (!modelEditor.start(args, {}, true)) {
            modelError = "Cannot open Xovium Model Editor: " + modelEditor.error;
            return;
        }
        editingModelName = models[index].name;
        previewOk = false; removalReady = false; removeConfirmed = false;
    }
    void defaults() {
        std::snprintf(s.prefix.data(), s.prefix.size(), "%s", (kit.parent_path() / "xovium").c_str());
        defaultsPrefix = s.prefix.data();
        worker.start(command("--defaults"), {}, true); job = Job::Defaults;
    }
    fs::path request() {
        fs::create_directories(kit / ".build/requests");
        std::string name = (kit / ".build/requests/profile-XXXXXX").string();
        std::vector<char> buffer(name.begin(), name.end()); buffer.push_back(0);
        int fd = mkstemp(buffer.data());
        if (fd < 0) throw std::runtime_error("Cannot save the installation request.");
        close(fd);
        std::ofstream file(buffer.data());
        file << s.json();
        file.close();
        if (!file) throw std::runtime_error("Cannot write the installation request.");
        return fs::path(buffer.data());
    }
    void launch(Job next) {
        if (worker.running() || picker.running() || modelsBusy()) return;
        try {
            error.clear();
            const bool removing = next == Job::Remove || next == Job::RemovePreview;
            auto args = command(next == Job::Install ? "--install" : next == Job::Preview ? "--preview" : next == Job::Remove ? "--uninstall" : "--uninstall-preview");
            if (!removing && simOnly) args = simCommand(next == Job::Preview);
            else if (!removing && unrealOnly) args = sceneCommand(next == Job::Preview);
            else if (!removing && cloudsOnly) args = cloudCommand(next == Job::Preview);
            else if (!removing) args.push_back(request().string());
            fs::create_directories(kit / ".build/logs");
            auto now = std::chrono::system_clock::now().time_since_epoch().count();
            logPath = kit / ".build/logs" / (std::to_string(now) + ".log");
            if (!worker.start(args, logPath)) { error = worker.error; return; }
            job = next;
            resetLog = true; autoScroll = true;
            if (next == Job::Preview) { previewOk = false; reviewed = planKey(); }
            if (next == Job::RemovePreview) { removalReady = false; removeConfirmed = false; }
            stage = removing ? "Checking managed installation" : "Checking your selection";
            if (next == Job::Install) selectionStep = unrealOnly ? 3 : 2;
            if (next == Job::Install || next == Job::Remove) step = 7;
        } catch (const std::exception& e) { error = e.what(); }
    }
    void poll() {
        bool wasRunning = worker.running();
        worker.poll();
        if (wasRunning && !worker.running()) {
            if (job == Job::Defaults) {
                if (worker.status == 0) {
                    std::istringstream stream(worker.output);
                    std::string path, accepted;
                    std::getline(stream, path); std::getline(stream, accepted);
                    if (!path.empty()) {
                        defaultsPrefix = path;
                        if (!prefixEdited) std::snprintf(s.prefix.data(), s.prefix.size(), "%s", path.c_str());
                    }
                    s.license = accepted == "accepted";
                    std::string version, port;
                    if (std::getline(stream, version)) {
                        if (!toolsEdited) {
                            for (int i = 0; i < IM_ARRAYSIZE(qgcVersions); ++i) if (version == qgcVersions[i]) s.qgcVersion = i;
                        }
                    }
                    RouterPorts parsed = defaultRouterPorts; bool complete = true;
                    for (auto& value : parsed) {
                        if (!std::getline(stream, port)) { complete = false; break; }
                        try { size_t used; value = std::stoi(port, &used); if (used != port.size()) complete = false; }
                        catch (...) { complete = false; }
                    }
                    if (!toolsEdited && complete && routerError(parsed).empty()) s.routerPorts = parsed;
                    std::string px4Version, existing;
                    if (std::getline(stream, px4Version)) {
                        if (!toolsEdited) {
                            for (int i = 0; i < IM_ARRAYSIZE(px4Releases); ++i) if (px4Version == px4Releases[i].version) s.selectPx4(i);
                        }
                        if (std::getline(stream, existing) && existing == "installed") installedPx4 = px4Version;
                    }
                    std::string world, model, modelPath, modelBase;
                    if (std::getline(stream, world) && std::getline(stream, model) &&
                        std::getline(stream, modelPath) && std::getline(stream, modelBase)) {
                        installedDynamic = world == "dynamic";
                        if (!sharedEdited) {
                            for (int i = 0; i < IM_ARRAYSIZE(sharedWorldIds); ++i) if (world == sharedWorldIds[i]) s.shared.world = i;
                            for (int i = 0; i < IM_ARRAYSIZE(sharedModelIds); ++i) if (model == sharedModelIds[i]) s.shared.model = i;
                            for (int i = 0; i < 2; ++i) if (modelBase == sharedModelIds[i]) s.shared.baseModel = i;
                            if (modelPath.size() < s.shared.modelPath.size())
                                std::snprintf(s.shared.modelPath.data(), s.shared.modelPath.size(), "%s", modelPath.c_str());
                        }
                    }
                    std::string vehicle, harmonic, jetty;
                    if (std::getline(stream, vehicle) && std::getline(stream, harmonic) && std::getline(stream, jetty)) {
                        s.apModel = vehicle == "iris" ? 2 : vehicle == "r1_rover" ? 1 : 0;
                        s.apHarmonic = harmonic == "1"; s.apJetty = jetty == "1";
                        std::string router, ros;
                        if (std::getline(stream, router) && std::getline(stream, ros) && !toolsEdited) {
                            s.ros = ros == "1";
                            s.router = s.ros || router == "1";
                        }
                    }
                    std::string catapult;
                    if (std::getline(stream, catapult) && !catapultEdited) s.catapult = catapult == "catapult";
                    if (std::getline(stream, catapult) && !apCatapultEdited) s.apCatapult = catapult == "catapult";
                    std::string scene;
                    if (std::getline(stream, scene) && !sharedEdited) {
                        for (int i = 0; i < IM_ARRAYSIZE(sceneIds); ++i) {
                            if (scene == sceneIds[i]) { s.openScene = true; s.sceneMode = i; }
                        }
                    }
                    std::string camera;
                    if (std::getline(stream, camera) && !cameraEdited) {
                        s.wetCover = camera == "realistic-rain";
                        s.gazeboCamera = (camera == "realistic" || s.wetCover) ? 1 : 0;
                    }
                    BatterySettings savedPack;
                    savedPack.read(stream);
                    if (!batteryEdited) s.battery = savedPack;
                    bool enabled;
                    int base, height;
                    std::string quality;
                    if (stream >> enabled >> base >> height >> quality >> existingInstall && !cloudsEdited) {
                        s.clouds = enabled; s.cloudBase = base; s.cloudHeight = height;
                        s.cloudQuality = quality == "lite";
                    }
                    std::string gps, apGps;
                    if (stream >> gps >> apGps) {
                        for (int i = 0; i < IM_ARRAYSIZE(gpsModes); ++i) {
                            if (!gpsEdited && gps == gpsModes[i]) s.gps = i;
                            if (!apGpsEdited && apGps == gpsModes[i]) s.apGps = i;
                        }
                    }
                } else error = worker.output + worker.diagnostics;
                worker.output.clear(); job = Job::None;
            } else if (job == Job::Install && worker.status == 0) {
                existingInstall = true;
                defaultsPrefix = s.prefix.data(); modelsRefreshPending = true;
                if (!s.ardupilot && !cloudsOnly && !simOnly) installedDynamic = s.shared.world == 1;
            }
            else if (job == Job::Preview) previewOk = worker.status == 0 && reviewed == planKey();
            else if (job == Job::RemovePreview) removalReady = worker.status == 0;
            else if (job == Job::Remove) modelsRefreshPending = true;
        }
        const bool infoWasRunning = modelInfo.running();
        modelInfo.poll();
        if (infoWasRunning && !modelInfo.running()) {
            try {
                if (modelInfo.status != 0)
                    throw std::runtime_error("Cannot read the model library: " + modelInfo.diagnostics + modelInfo.output);
                models = parseModelInfo(modelInfo.output);
                modelsPrefix = modelInfoPrefix; modelsLoaded = true;
            } catch (const std::exception& e) { modelError = e.what(); modelsLoaded = false; }
        }
        const bool editorWasRunning = modelEditor.running();
        modelEditor.poll();
        if (editorWasRunning && !modelEditor.running()) {
            if (modelEditor.status != 0) {
                auto details = modelEditor.diagnostics + modelEditor.output;
                if (details.size() > 3000) details = details.substr(details.size() - 3000);
                modelError = "Editor exited with status " + std::to_string(modelEditor.status) + ". " + details;
            } else modelNotice = editingModelName == "SITL world" ? "Editor closed. Saved world settings apply on the next launch."
                                                                  : "Editor closed. The cards show the saved model contents.";
            modelsRefreshPending = true;
            previewOk = false;
        }
        auth.poll(worker.running() && (job == Job::Install || job == Job::Remove));
        picker.poll();
        if (pickerTarget && !picker.running()) {
            if (picker.status == 0) {
                try {
                    std::string value = pickerPath(picker.output);
                    auto& target = pathTarget(pickerTarget);
                    if (value.size() >= target.size()) throw std::runtime_error("The selected path is too long.");
                    std::snprintf(target.data(), target.size(), "%s", value.c_str());
                    if (pickerTarget == 2) prefixEdited = true;
                    if (pickerTarget == 3) sharedEdited = true;
                    error.clear(); previewOk = false;
                    previewPending = step == 6;
                } catch (const std::exception& e) { error = e.what(); }
            } else if (picker.status != 1 || !picker.diagnostics.empty() || !picker.output.empty()) {
                error = "File chooser failed: " + picker.diagnostics + picker.output +
                        " You can type or paste the full path in the field.";
            }
            pickerTarget = 0;
        }
        if (previewPending && !worker.running() && !modelsBusy()) {
            previewPending = false;
            if (step == 6) launch(Job::Preview);
        }
        if (step == 5 && !modelsBusy() && !worker.running() && !picker.running() &&
            (modelsRefreshPending || (modelsLoaded && modelsPrefix != s.prefix.data()))) refreshModels();
        if (worker.running() && (job == Job::Install || job == Job::Remove)) {
            auto pos = worker.output.rfind("[install] ");
            if (pos != std::string::npos) stage = worker.output.substr(pos, worker.output.find('\n', pos) - pos);
        }
    }
    std::array<char, 4096>& pathTarget(int target) {
        if (target == 1) return s.archive;
        if (target == 2) return s.prefix;
        if (target == 3) return s.shared.modelPath;
        throw std::runtime_error("Unknown file chooser target.");
    }
    void choosePath(int target) {
        if (picker.running()) return;
        const bool directory = target == 2;
        std::string title = target == 1 ? "Select the official UE 5.6.1 Linux ZIP" : target == 2 ?
            "Choose the installation folder" : "Select your shared .xovmodel or model.sdf";
        std::vector<std::string> args = {"zenity", "--file-selection", "--title=" + title};
        if (directory) args.push_back("--directory");
        else {
            const char* filter = target == 1 ? "ZIP | *.zip" : "Shared vehicle model | *.xovmodel model.sdf";
            args.push_back(std::string("--file-filter=") + filter);
        }
        const char* current = pathTarget(target).data();
        if (*current) {
            std::string initial = current;
            if (directory && initial.back() != '/') initial += '/';
            args.push_back("--filename=" + initial);
        }
        if (picker.start(args, {}, true)) pickerTarget = target;
        else error = "File chooser unavailable. Type or paste the full path in the field.";
    }
    void navigate(int target, bool sceneReview = false, bool cloudReview = false) {
        if (target > 0 && !s.sitl) target = 0;
        if (target > 1 && !s.autopilot) target = 1;
        simOnly = target == 6 && !s.ardupilot && !cloudReview && !sceneReview &&
                  ((step == 2 && simTab) || (step == 6 && simOnly));
        unrealOnly = target == 6 && (sceneReview || (step == 6 && unrealOnly));
        cloudsOnly = target == 6 && (cloudReview || (step == 6 && cloudsOnly));
        step = target;
        if (step == 5) modelsRefreshPending = true;
        furthest = std::max(furthest, step);
        if (step == 6) launch(Job::Preview);
    }
    void manage() {
        if (step < 7) selectionStep = (cloudsOnly || simOnly) ? 2 : unrealOnly ? 3 : step;
        step = 8;
    }
    void returnToSelection() {
        previewOk = false;
        navigate(std::clamp(selectionStep, 0, std::min(furthest, 6)));
    }
    void back() {
        int previous = (cloudsOnly || simOnly) ? 2 : unrealOnly ? 3 : step - 1;
        simOnly = cloudsOnly = unrealOnly = false;
        step = std::max(0, previous); previewOk = false;
        if (step == 5) modelsRefreshPending = true;
    }
};

void hint(const char* text) { ui::PushStyleColor(ImGuiCol_Text, muted); ui::TextWrapped("%s", text); ui::PopStyleColor(); }
void heading(const char* title, const char* description) {
    ui::PushFont(titleFont); ui::TextWrapped("%s", title); ui::PopFont();
    ui::Spacing(); hint(description); ui::Dummy({0, 16});
}
void section(const char* label) {
    ui::Dummy({0, 9}); ui::TextColored(accent, "%s", label); ui::Separator(); ui::Dummy({0, 5});
}
void check(const char* title, bool& value, const char* description) {
    ui::Checkbox(title, &value);
    ui::Indent(29); hint(description); ui::Unindent(29); ui::Dummy({0, 4});
}
bool primary(const char* label, ImVec2 size = {180, 42}) {
    ui::PushStyleColor(ImGuiCol_Button, ImVec4{0.16f, 0.43f, 0.66f, 1});
    ui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4{0.22f, 0.53f, 0.78f, 1});
    bool result = ui::Button(label, size); ui::PopStyleColor(2); return result;
}
void line(const char* key, const std::string& value) {
    ui::TextColored(muted, "%s", key);
    ui::SameLine(std::max(172.f, ui::GetItemRectMax().x - ui::GetWindowPos().x + 12.f));
    ui::TextWrapped("%s", value.c_str());
}
void logs(App& a, float height) {
    bool toEnd = ui::Checkbox("Follow output", &a.autoScroll) && a.autoScroll;
    ui::SameLine(); if (ui::SmallButton("Latest")) { a.autoScroll = true; toEnd = true; }
    ui::SameLine(); const bool reflow = ui::Checkbox("Wrap lines", &a.wrapLogs);
    ui::SameLine(); if (ui::SmallButton("Copy")) ui::SetClipboardText(a.displayedLog.c_str());
    ui::SameLine(); if (ui::SmallButton("Full log") && !a.logPath.empty()) openUrl(a.logPath.string());
    const auto flags = ImGuiWindowFlags_AlwaysVerticalScrollbar |
                       (a.wrapLogs ? ImGuiWindowFlags_None : ImGuiWindowFlags_HorizontalScrollbar);
    ui::BeginChild("output", {0, height}, ImGuiChildFlags_Borders, flags);
    const float y = ui::GetScrollY(), maximum = ui::GetScrollMaxY();
    const bool hovered = ui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem);
    const bool upwardWheel = hovered && ui::GetIO().MouseWheel > 0;
    const bool scrollDrag = ui::IsMouseDown(ImGuiMouseButton_Left) && y < maximum - 2 && (hovered || y < a.previousLogY - 2);
    const bool keyboardScroll = ui::IsWindowFocused() &&
        (ui::IsKeyPressed(ImGuiKey_PageUp) || ui::IsKeyPressed(ImGuiKey_Home) || ui::IsKeyPressed(ImGuiKey_UpArrow));
    if (!a.resetLog && !toEnd && !reflow && (upwardWheel || scrollDrag || keyboardScroll))
        a.autoScroll = false;
    bool updated = false;
    if (a.resetLog || (a.autoScroll && (a.logRevision != a.worker.outputRevision || toEnd))) {
        a.displayedLog = a.worker.output;
        a.logRevision = a.worker.outputRevision;
        updated = true;
    }
    ui::PushStyleColor(ImGuiCol_Text, ImVec4{0.72f, 0.79f, 0.84f, 1});
    if (a.wrapLogs) ui::PushTextWrapPos(0);
    ui::TextUnformatted(a.displayedLog.c_str());
    if (a.wrapLogs) ui::PopTextWrapPos();
    ui::PopStyleColor();
    if (a.autoScroll && (updated || toEnd || reflow)) ui::SetScrollHereY(1.f);
    a.previousLogY = y;
    a.resetLog = false;
    ui::EndChild();
}

void requirements(int simulator) {
    const auto& spec = simulatorRequirements[simulator];
    ui::PushID(simulator); ui::Indent(29);
    hint(("Free space: about " + std::to_string(spec.diskGiB) + " GiB extra (kit estimate; shared PX4 counted once).").c_str());
    hint(spec.cpuRam); hint(spec.gpu);
    if (ui::SmallButton("Requirements source ↗")) openUrl(spec.source);
    ui::Unindent(29); ui::Dummy({0, 6}); ui::PopID();
}
void gazeboBattery(App& a) {
    auto& pack = a.s.battery;
    ui::BeginDisabled(!a.s.gazebo());
    if (ui::Checkbox("Battery simulation (Gazebo only)", &pack.enabled)) {
        a.batteryEdited = true; a.previewOk = false;
    }
    if (pack.enabled) {
        ui::SameLine();
        if (ui::Button("Configure battery...")) {
            a.batteryDraft = pack;
            ui::OpenPopup("Gazebo battery");
        }
        hint(pack.summary().c_str());
    }
    ui::EndDisabled();
    hint("Sends voltage, current and charge to PX4 on supported aircraft. Rovers keep the PX4 battery. Requires plugin access or a local clone.");
    ui::SetNextWindowSize({830, std::clamp(ui::GetIO().DisplaySize.y - 70.f, 610.f, 840.f)}, ImGuiCond_Appearing);
    if (!ui::BeginPopupModal("Gazebo battery", nullptr, ImGuiWindowFlags_NoResize)) return;
    auto& b = a.batteryDraft;
    hint("Each flight starts with this pack. Loads and cutoff delays use simulation time.");
    if (ui::BeginTable("Battery", 3, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY,
                       {0, ui::GetContentRegionAvail().y - 180})) {
        ui::TableSetupColumn("Setting", ImGuiTableColumnFlags_WidthFixed, 215);
        ui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthFixed, 118);
        ui::TableSetupColumn("How it works", ImGuiTableColumnFlags_WidthStretch);
        ui::TableSetupScrollFreeze(0, 1); ui::TableHeadersRow();
        auto row = [](const char* label, const char* help) {
            ui::TableNextRow(); ui::TableSetColumnIndex(0); ui::AlignTextToFramePadding(); ui::TextUnformatted(label);
            ui::TableSetColumnIndex(2); ui::AlignTextToFramePadding(); ui::TextWrapped("%s", help);
            ui::TableSetColumnIndex(1); ui::SetNextItemWidth(-1);
        };
        auto number = [&](const char* label, double& value, const char* help, double scale = 1) {
            row(label, help);
            double shown = value * scale;
            ui::PushID(label);
            if (ui::InputDouble("##value", &shown, 0, 0, "%.8g")) value = shown / scale;
            ui::PopID();
        };
        row("Chemistry", "Sets the default curve and resets the cutoff.");
        if (ui::Combo("##chemistry", &b.chemistry, "LiPo\0Li-ion\0")) b.cutoff = b.chemistry ? 2.8 : 3.2;
        row("Cells in series", "PX4 receives up to 10 individual cell voltages.");
        ui::InputInt("##cells", &b.cells, 0, 0);
        number("Capacity (mAh)", b.capacity, "Total charge of the pack when full.");
        number("Initial charge (%)", b.charge, "Use 0 for empty or 100 for full.", 100);
        number("Pack resistance (ohm)", b.resistance, "Controls voltage sag under load.");
        number("Cutoff (V per cell)", b.cutoff, "Loaded voltage threshold. Use 0 to disable it.");
        number("Cutoff delay (s)", b.cutoffDelay, "Time below cutoff before power disconnects.");
        number("Avionics (W)", b.avionics, "Constant load, even when motors are idle.");
        number("Motor efficiency (%)", b.efficiency, "Input power converted to shaft power.", 100);
        number("Motor reference (V)", b.reference, "Voltage for full speed. Use 0 for no limit.");
        number("Current limit (A)", b.current, "Use 0 to disable the current limit.");
        number("Overcurrent delay (s)", b.currentDelay, "Time above the limit before power disconnects.");
        ui::EndTable();
    }
    ui::TextUnformatted("Custom resting voltage curve (optional)");
    ui::SetNextItemWidth(-1);
    ui::InputTextWithHint("##curve", "0 3.2, 0.5 3.7, 1 4.2", b.curve.data(), b.curve.size());
    hint("Pair charge (0 to 1) with volts per cell. Separate pairs with commas or leave blank.");
    auto error = b.error();
    if (error.empty()) ui::TextColored(green, "%s", b.summary().c_str());
    else ui::TextColored(amber, "%s", error.c_str());
    if (ui::Button("Reset defaults")) { b = BatterySettings{}; b.enabled = true; }
    ui::SameLine(); ui::BeginDisabled(!error.empty());
    if (ui::Button("Apply")) { pack = b; a.batteryEdited = true; a.previewOk = false; ui::CloseCurrentPopup(); }
    ui::EndDisabled(); ui::SameLine(); if (ui::Button("Cancel")) ui::CloseCurrentPopup();
    ui::EndPopup();
}
void routerAdvanced(App& a) {
    ui::SetNextWindowSize({780, 620}, ImGuiCond_Appearing);
    if (ui::BeginPopupModal("MAVLink Router - Advanced", nullptr, ImGuiWindowFlags_NoResize)) {
        hint("The installer sets the autopilot and QGC ports. Use the matching telemetry and command ports in other applications.");
        if (ui::BeginTable("Ports", 3, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY, {0, 345})) {
            ui::TableSetupColumn("Role", ImGuiTableColumnFlags_WidthFixed, 205);
            ui::TableSetupColumn("Port", ImGuiTableColumnFlags_WidthFixed, 85);
            ui::TableSetupColumn("Direction / purpose", ImGuiTableColumnFlags_WidthStretch);
            ui::TableSetupScrollFreeze(0, 1); ui::TableHeadersRow();
            for (int i = 0; i < 11; ++i) {
                ui::PushID(i); ui::TableNextRow(); ui::TableNextColumn(); ui::TextWrapped("%s", routerRoles[i]);
                ui::TableNextColumn(); ui::SetNextItemWidth(-1); ui::InputInt("##port", &a.routerDraft[i], 0, 0);
                ui::TableNextColumn(); ui::TextWrapped("%s", routerDirections[i]); ui::PopID();
            }
            ui::EndTable();
        }
        hint("UDP is used unless marked TCP. Existing listen/destination addresses are preserved. Restart the managed router after installation to apply changes.");
        const auto error = routerError(a.routerDraft);
        if (!error.empty()) ui::TextColored(amber, "%s", error.c_str());
        if (ui::Button("Reset defaults")) a.routerDraft = defaultRouterPorts;
        ui::SameLine(); ui::BeginDisabled(!error.empty());
        if (ui::Button("Apply")) { a.s.routerPorts = a.routerDraft; a.toolsEdited = true; a.previewOk = false; ui::CloseCurrentPopup(); }
        ui::EndDisabled(); ui::SameLine(); if (ui::Button("Cancel")) ui::CloseCurrentPopup();
        ui::EndPopup();
    }
}
void sharedTools(App& a) {
    auto& s = a.s;
    if (!s.ardupilot) hint("These tools are shared by all selected simulators.");
    if (ui::Checkbox("QGroundControl", &s.qgc)) a.toolsEdited = true;
    if (s.qgc) {
        ui::SetNextItemWidth(235);
        if (ui::Combo("QGC version", &s.qgcVersion, qgcVersionLabels, IM_ARRAYSIZE(qgcVersionLabels))) a.toolsEdited = true;
        hint("Official Linux AppImages with verified checksums. 5.0.8 is the kit-tested default.");
    }
    if (ui::Checkbox("ROS 2 Jazzy (MAVROS)", &s.ros)) {
        if (s.ros) s.router = true;
        a.toolsEdited = true;
        a.previewOk = false;
    }
    hint("Share telemetry with ROS 2 and MAVLink clients. Use --no-ros to skip MAVROS for one session.");
    ui::BeginDisabled(s.ros);
    if (ui::Checkbox("MAVLink Router", &s.router)) a.toolsEdited = true;
    ui::EndDisabled();
    ui::SameLine(); ui::BeginDisabled(!s.router);
    if (ui::Button("Advanced...")) { a.routerDraft = s.routerPorts; ui::OpenPopup("MAVLink Router - Advanced"); }
    ui::EndDisabled();
    if (s.ros) hint("Sessions start MAVROS and a local MAVLink Router automatically.");
    else if (s.router) hint(("Start MAVLink Router to relay telemetry. QGC listens on UDP " + std::to_string(s.routerPorts[1]) + ".").c_str());
    routerAdvanced(a);
}
void cloudControls(App& a) {
    auto& s = a.s;
    if (!s.cloudTarget()) return;
    bool changed = ui::Checkbox("Fly-through clouds", &s.clouds);
    if (a.existingInstall && a.defaultsPrefix == s.prefix.data()) {
        ui::SameLine(300);
        ui::BeginDisabled(a.worker.running() || a.picker.running() || a.modelsBusy());
        if (ui::Button("Review clouds only")) a.navigate(6, false, true);
        ui::EndDisabled();
    }
    if (s.clouds) {
        hint("Applies to all installed 3D simulators. Requires access to the private cloud plugin or a local checkout.");
        ui::SetNextItemWidth(136);
        changed |= ui::Combo("Quality", &s.cloudQuality, "Balanced\0Lite\0");
        ui::SameLine(); ui::SetNextItemWidth(150);
        changed |= ui::InputInt("Base (m)", &s.cloudBase, 10, 100);
        ui::SameLine(); ui::SetNextItemWidth(140);
        changed |= ui::InputInt("Thickness (m)", &s.cloudHeight, 10, 100);
        if (s.cloudBase < 1 || s.cloudBase > 30000 || s.cloudHeight < 20 || s.cloudHeight > 5000)
            ui::TextColored(amber, "Use a base of 1 to 30000 m and a thickness of 20 to 5000 m.");
        else hint("Lite reduces rendering cost in Gazebo and Unreal. FlightGear and Isaac Sim use their own rendering settings.");
    }
    if (changed) { a.cloudsEdited = true; a.previewOk = false; }
}

void gazeboGps(App& a) {
    auto& s = a.s;
    if (!s.gpsSupported()) {
        hint("Real GPS requires PX4 1.16.x. This release uses the stock GPS receiver.");
        return;
    }
    ui::SetNextItemWidth(200);
    if (ui::Combo("Gazebo Real GPS", s.ardupilot ? &s.apGps : &s.gps, gpsLabels, IM_ARRAYSIZE(gpsLabels))) {
        (s.ardupilot ? a.apGpsEdited : a.gpsEdited) = true;
        a.previewOk = false;
    }
    if (s.gpsMode()) {
        hint(s.ardupilot ? "Publishes Gazebo NavSat data. ArduPilot keeps its own SITL GPS."
                         : "Updates the PX4 Gazebo bridge to report simulated fixes, accuracy and satellite count.");
    }
}

void simulators(App& a) {
    auto& s = a.s;
    if (s.ardupilot) {
        heading("ArduPilot simulation", "Native SITL runs without a 3D simulator. Add Gazebo for a visual world and external physics.");
        line("Included", "ArduPlane, Rover and ArduCopter");
        hint("Allow 10 GiB for the source, compiler cache, editor and vehicle binaries.");
        if (ui::Checkbox("Catapult launch", &s.apCatapult)) { a.apCatapultEdited = true; a.previewOk = false; }
        hint("Launch the Cessna once when ArduPlane arms, in native SITL or Gazebo.");
        section("OPTIONAL GAZEBO SESSIONS");
        if (ui::Checkbox("Gazebo Harmonic", &s.apHarmonic)) a.previewOk = false;
        ui::SameLine(300);
        if (ui::Checkbox("Gazebo Jetty", &s.apJetty)) a.previewOk = false;
        hint("Each selected version gets its own ArduPilot JSON plugin. Choose the version when launching a session.");
        if (s.apHarmonic || s.apJetty) gazeboGps(a);
        cloudControls(a);
        section("SHARED TOOLS");
        sharedTools(a);
        return;
    }
    heading("Choose your simulators", "Selections stay active across tabs. Configure QGroundControl, MAVLink Router and ROS 2 in Shared tools.");
    hint("Space figures include builds and caches. Reserve 10 GiB once for shared PX4/tools; custom models need extra space.");
    ui::BeginDisabled(a.simTab);
    if (ui::Checkbox("Catapult launch", &s.catapult)) { a.catapultEdited = true; a.previewOk = false; }
    hint("Launch once when PX4 arms in any simulator. Applies to the Cessna and custom models using Cessna physics.");
    cloudControls(a);
    ui::EndDisabled();
    if (ui::BeginTabBar("Simulator types")) {
        const char* tabs[] = {"Recommended", "Lightweight", "FlightGear", "Isaac Sim", "Shared tools", "Xovium Sim"};
        for (int tab = 0; tab < IM_ARRAYSIZE(tabs); ++tab) {
            auto flags = !a.simulatorTabsInitialized && tab == 0 ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None;
            if (!ui::BeginTabItem(tabs[tab], nullptr, flags)) continue;
            ui::Dummy({0, 10});
            a.simTab = tab == 5;
            if (a.simTab) {
                section("RC CESSNA  /  PX4 SITL  /  DYNAMIC TERRAIN");
                hint("This tab installs Xovium Sim separately. Your selections in other tabs and existing simulator settings stay unchanged.");
                hint("The C++ core handles flight, terrain and ground contact. Headless mode downloads only elevation tiles as you fly.");
                if (std::string(s.px4().version).rfind("1.16.", 0) != 0)
                    ui::TextColored(amber, "Choose PX4 1.16.x on the Autopilot page.");
                ui::Dummy({0, 8});
                ui::Checkbox("Include the Unreal Engine 5.6 viewer", &a.simViewer);
                if (a.simViewer) {
                    hint("The viewer also loads satellite imagery. You can still run headless.");
                    if (s.hasEngine()) hint("The installed engine will be reused.");
                    else {
                        if (ui::Button("Download UE 5.6.1 from Epic")) openUrl("https://www.unrealengine.com/en-US/linux");
                        ui::SetNextItemWidth(std::max(180.f, ui::GetContentRegionAvail().x - 108));
                        ui::InputTextWithHint("##sim-archive", "Official Linux UE 5.6 ZIP", s.archive.data(), s.archive.size());
                        ui::SameLine(); if (ui::Button("Browse...##sim-ue")) a.choosePath(1);
                    }
                }
            } else if (tab == 0) {
                section("GAZEBO");
                ui::BeginDisabled(!s.px4().jetty); ui::Checkbox("Gazebo Jetty", &s.jetty); ui::EndDisabled();
                hint("PX4 support: 1.17.0 native; 1.16.0–1.16.2 with a compatibility adapter. Unavailable for 1.15.x.");
                if (s.jetty && s.px4().jetty == 1) {
                    ui::PushStyleColor(ImGuiCol_Text, amber);
                    ui::TextWrapped("(PX4 source will be modified to support this simulator)"); ui::PopStyleColor();
                } else if (!s.px4().jetty) hint("Choose Harmonic below, or select PX4 1.16.x / 1.17.0 on the Autopilot page.");
                ui::Checkbox("Gazebo Harmonic", &s.harmonic);
                hint("PX4 support: 1.15.0–1.15.4, 1.16.0–1.16.2 and 1.17.0 (native).");
                if (s.jetty && s.harmonic) {
                    ui::SetNextItemWidth(200); ui::Combo("Active PX4 backend", &s.backend, "Jetty\0Harmonic\0");
                    hint("Both can be installed. One Gazebo ABI is active in PX4; switching later requires a rebuild.");
                } else if (s.gazebo()) s.backend = s.jetty ? 0 : 1;
                if (s.gazebo()) {
                    ui::SetNextItemWidth(200);
                    if (ui::Combo("Gazebo camera", &s.gazeboCamera, "Enhanced\0Realistic\0")) {
                        a.cameraEdited = true; a.previewOk = false;
                    }
                    if (s.gazeboCamera == 1) {
                        hint("Blur, shake, vibration and rolling shutter. Requires private Git access or a local clone.");
                        if (ui::Checkbox("Rain on camera cover", &s.wetCover)) {
                            a.cameraEdited = true; a.previewOk = false;
                        }
                        if (s.wetCover) hint("Starts with 64 drops per cover. Rain falls at 12 mm/h. Collection depends on camera motion and orientation.");
                    } else hint("Streams the original RGB camera views over RTP/H.264.");
                    gazeboGps(a);
                }
                gazeboBattery(a);
                requirements(s.backend);
                section("UNREAL ENGINE");
                ui::BeginDisabled(!s.px4().nativeBridges); ui::Checkbox("Unreal Engine 5", &s.unreal); ui::EndDisabled();
                hint("PX4 support: 1.15.0–1.15.4, 1.16.0–1.16.2 and 1.17.0."); requirements(5);
                if (s.unreal && s.hasEngine()) {
                    hint("The installed Unreal Engine will be reused. No ZIP is needed.");
                } else if (s.unreal) {
                    if (ui::Button("UE 5.6.1  ↗  Epic download / sign in")) openUrl("https://www.unrealengine.com/en-US/linux");
                    hint("Download the official Linux ZIP from Epic, then select it here.");
                    ui::SetNextItemWidth(std::max(180.f, ui::GetContentRegionAvail().x - 108));
                    ui::InputTextWithHint("##archive", "/path/to/Linux_Unreal_Engine_5.6.1.zip", s.archive.data(), s.archive.size());
                    ui::SameLine(); if (ui::Button("Browse...##ue")) a.choosePath(1);
                }
            } else if (tab == 1) {
                check("Lightweight simulation", s.sih, "Runs PX4 built-in airplane physics or the native R1 rover ground model without a 3D simulator. QGroundControl is optional."); requirements(4);
            } else if (tab == 2) {
                ui::BeginDisabled(!s.px4().nativeBridges); ui::Checkbox("FlightGear 2020.3", &s.flightgear); ui::EndDisabled();
                hint("PX4 support: 1.15.0–1.15.4, 1.16.0–1.16.2 and 1.17.0.");
                hint("Cessna streams two independent 1080p cameras over local RTP/H.264. Front uses UDP 5606 and bottom uses UDP 5604.");
                hint("The installer builds a private FlightGear 2020.3.18 renderer and uses the Ubuntu scenery data."); requirements(2);
            } else if (tab == 3) {
                ui::BeginDisabled(!s.px4().nativeBridges); check("Isaac Sim (PhysX)", s.isaacPhysx, "NVIDIA Isaac Sim supplies physics and 3D visualization. Requires an NVIDIA RTX GPU."); ui::EndDisabled();
                hint("PX4 support: 1.15.0–1.15.4, 1.16.0–1.16.2 and 1.17.0."); requirements(3);
                if (s.isaac()) {
                    ui::Checkbox("I accept the NVIDIA Omniverse license", &s.license);
                    ui::SameLine(); if (ui::SmallButton("Read ↗")) openUrl("https://docs.omniverse.nvidia.com/platform/latest/common/NVIDIA_Omniverse_License_Agreement.html");
                }
            } else sharedTools(a);
            ui::EndTabItem();
        }
        ui::EndTabBar(); a.simulatorTabsInitialized = true;
    }
    if (a.simTab) return;
    std::string selected;
    for (int i = 0; i < 6; ++i) if (s.selected(i)) { if (!selected.empty()) selected += ", "; selected += simNames[i]; }
    hint(("Selected: " + (selected.empty() ? std::string("none") : selected)).c_str());
}

void worldsPage(App& a) {
    if (a.s.ardupilot) {
        heading("SITL airfield", "The world origin and starting heading apply to all ArduPilot sessions.");
        section("WORLD SETTINGS");
        hint("Edit geographic coordinates, elevation, heading, physics and model positions. Gazebo also loads the airfield geometry. Native SITL uses its built-in terrain.");
        ui::Dummy({0, 12});
        ui::BeginDisabled(a.worker.running() || a.modelsBusy() || a.picker.running());
        if (primary("Edit world", {190, 42})) a.editWorld();
        ui::EndDisabled();
        if (a.modelEditor.running()) hint("Save the world and close the editor to continue.");
        else if (!a.modelError.empty()) ui::TextWrapped("%s", a.modelError.c_str());
        else if (!a.modelNotice.empty()) hint(a.modelNotice.c_str());
        section("INSTALL LOCATION");
        ui::SetNextItemWidth(-1);
        if (ui::InputText("##world-prefix", a.s.prefix.data(), a.s.prefix.size())) {
            a.prefixEdited = true; a.previewOk = false; a.modelNotice.clear();
        }
        hint("Choose the installation folder before editing. The editor uses a staged copy until the world is installed at shared/worlds/sitl/world.sdf.");
        return;
    }
    heading("Choose a world", "One shared world is used by every selected simulator.");
    section("SHARED WORLD");
    ui::SetNextItemWidth(-1);
    if (ui::Combo("##shared-world", &a.s.shared.world, sharedWorlds, IM_ARRAYSIZE(sharedWorlds))) {
        a.sharedEdited = true; a.previewOk = false;
    }
    if (a.s.shared.world == 0)
        hint("Baylands is installed in shared/worlds/baylands and converted for each selected simulator.");
    else {
        hint("Streams geographic terrain using shared/worlds/dynamic_terrain/terrain.json. All simulators reuse the shared terrain cache.");
        hint("Allow another 10 GiB for builds and the initial terrain cache. Downloaded terrain can grow.");
        if (a.s.unreal) {
            section("UNREAL ENGINE");
            if (ui::Checkbox("Buildings and LiDAR", &a.s.openScene)) {
                a.sharedEdited = true; a.previewOk = false;
            }
            if (a.s.openScene) {
                ui::SetNextItemWidth(-1);
                if (ui::Combo("##scene-mode", &a.s.sceneMode, sceneModes, IM_ARRAYSIZE(sceneModes))) {
                    a.sharedEdited = true; a.previewOk = false;
                }
                if (a.s.sceneMode == 0)
                    hint("Use Irchelpark in Zurich for Unreal and its PX4 home. Other simulators keep the shared location.");
                else if (a.s.sceneMode == 1)
                    hint("Use the location and imagery in terrain.json. Satellite data supplies estimated trees and bushes. No measured LiDAR.");
                else
                    hint("Use Swiss imagery and available LiDAR near the shared location. Satellite estimates fill gaps in vegetation coverage.");
                hint("Stream buildings, vegetation, roads and raised bridges as you fly. Bridge heights may be estimated. New areas need internet access. No API keys. Allow 3 GiB extra.");
            }
            if (a.installedDynamic && a.s.hasEngine() && a.defaultsPrefix == a.s.prefix.data()) {
                ui::Dummy({0, 6});
                ui::BeginDisabled(a.worker.running() || a.modelsBusy() || a.picker.running());
                if (ui::Button("Review Unreal only")) a.navigate(6, true);
                ui::EndDisabled();
                hint("Apply this setting to installed Unreal. Keep the existing vehicle, shared scripts and other simulators.");
            }
        }
    }
    if (a.s.sih)
        hint("Lightweight simulation: the rover collides with the selected terrain. PX4 built-in airplane physics retains its flat ground; the selected world is shown in the optional viewer.");
}
void modelsPage(App& a) {
    if (a.s.ardupilot) {
        heading("Choose your default vehicle", "All three vehicles are installed. Switch between them in the launcher.");
        section("ARDUPILOT SITL");
        for (int i = 0; i < 3; ++i)
            if (ui::Selectable(apModels[i], a.s.apModel == i, 0, {0, 44})) {
                a.s.apModel = i; a.sharedEdited = true; a.previewOk = false;
            }
        hint("Native SITL uses ArduPilot's matching flight or ground model. Gazebo uses the editable Cessna or R1, or the upstream Iris model.");
        return;
    }
    heading("Choose a model", "One shared model is used by every selected simulator.");
    auto& shared = a.s.shared;
    section("SHARED MODEL");
    ui::SetNextItemWidth(-1);
    if (ui::Combo("##shared-model", &shared.model, sharedModels, IM_ARRAYSIZE(sharedModels))) {
        a.sharedEdited = true; a.previewOk = false;
    }
    if (shared.model == 2) {
        ui::TextUnformatted("Your .xovmodel or model.sdf");
        ui::SetNextItemWidth(std::max(180.f, ui::GetContentRegionAvail().x - 108));
        if (ui::InputTextWithHint("##shared-model-path", "/path/to/your/model.xovmodel", shared.modelPath.data(), shared.modelPath.size())) {
            a.sharedEdited = true; a.previewOk = false;
        }
        ui::SameLine(); if (ui::Button("Browse...##shared-model")) a.choosePath(3);
        ui::Dummy({0, 8}); ui::TextUnformatted("Physics and PX4 control mapping");
        ui::SetNextItemWidth(-1);
        if (ui::Combo("##shared-model-adapter", &shared.baseModel, modelAdapters, IM_ARRAYSIZE(modelAdapters))) {
            a.sharedEdited = true; a.previewOk = false;
        }
        hint("Portable .xovmodel bundles from Xovium Model Editor are stored in shared/models. Each launch converts missing or changed simulator models automatically. SDF imports remain supported.");
        hint("Choose the matching aircraft or rover adapter. Native simulators use that adapter's physics and controls; custom SDF dynamics are not translated automatically.");
    }
    if (a.s.flightgear && shared.adapter() == 0)
        hint("FlightGear uses the shared airplane visual with Rascal YASim flight dynamics; this is an approximation.");
    if (a.s.sih)
        hint("Lightweight simulation uses PX4's built-in airplane physics or native differential-drive rover physics.");
    section("YOUR SHARED LIBRARY");
    hint("Open the Sensors page to inspect and edit the shared Cessna and rover in Xovium Model Editor. Custom models use shared/models/custom/model.xovmodel. The conversion layer is in shared/transform.");
}
void sensorsPage(App& a) {
    heading("Model sensors & plugins", "Inspect the attachments saved in each shared model. Change a model in Xovium Model Editor to add, move or configure its sensors and plugins.");
    if (a.s.ardupilot)
        hint("Vehicle settings controls the ArduPilot system ID and Gazebo IMU. Native SITL supplies its own sensors. Iris uses the upstream model and system ID 1.");
    else if (a.s.shared.model == 2)
        hint("Your own model remains selected for simulation. These cards edit the Cessna and rover in the shared library.");
    if (a.modelEditor.running()) {
        ui::TextColored(accent, "Editing %s...", a.editingModelName.c_str());
        hint("Save your changes and close the editor to refresh these cards. Installation and removal are paused while the editor is open.");
    } else if (a.modelInfo.running()) ui::TextColored(accent, "Reading the model library...");
    else if (!a.modelNotice.empty()) hint(a.modelNotice.c_str());
    ui::BeginDisabled(a.worker.running() || a.picker.running() || a.modelsBusy());
    if (ui::SmallButton("Refresh model details")) { a.modelError.clear(); a.modelNotice.clear(); a.refreshModels(); }
    ui::EndDisabled();
    ui::Dummy({0, 8});
    const bool current = a.modelsLoaded && a.modelsPrefix == a.s.prefix.data();
    const int columns = ui::GetContentRegionAvail().x >= 700.f ? 2 : 1;
    if (ui::BeginTable("model-attachments", columns, ImGuiTableFlags_SizingStretchSame)) {
        for (size_t i = 0; i < a.models.size(); ++i) {
            const auto& model = a.models[i];
            ui::TableNextColumn(); ui::PushID(static_cast<int>(i));
            ui::BeginChild("model-card", {0, 0}, ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY,
                           ImGuiWindowFlags_NoScrollbar);
            ui::TextColored(accent, "%s", model.name.c_str());
            if (current) {
                ui::TextColored(model.available ? green : amber, "%s", model.available ? "Model available" : "Model unavailable");
                if (!model.status.empty()) hint(model.status.c_str());
            } else hint(a.modelInfo.running() ? "Loading model details..." : "Model details unavailable. Use Refresh to try again.");
            ui::Dummy({0, 3});
            const bool canEdit = current && model.editable && !a.worker.running() && !a.picker.running() && !a.modelsBusy();
            ui::BeginDisabled(!canEdit);
            if (primary("Change model", {-1, 40})) a.editModel(i);
            ui::EndDisabled();
            if (current && !model.editable && model.available)
                hint("The editor is unavailable. See the model status above.");
            if (current && model.available) {
                const auto attachments = [&](const char* title, const std::vector<std::string>& values) {
                    const std::string label = std::string(title) + " (" + std::to_string(values.size()) + ")";
                    section(label.c_str());
                    if (values.empty()) hint("None attached.");
                    for (const auto& value : values) {
                        ui::Bullet(); ui::SameLine(); ui::TextWrapped("%s", value.c_str());
                    }
                };
                attachments("SENSORS", model.sensors);
                attachments("PLUGINS", model.plugins);
                if (!model.path.empty() && ui::CollapsingHeader("Model file")) {
                    hint(model.path.c_str());
                    if (ui::SmallButton("Copy path")) ui::SetClipboardText(model.path.c_str());
                }
            }
            ui::EndChild(); ui::PopID();
        }
        ui::EndTable();
    }
    if (!a.modelError.empty()) { ui::Dummy({0, 10}); ui::TextWrapped("%s", a.modelError.c_str()); }
    ui::Dummy({0, 10});
    hint("These lists show model attachments. Each simulator supports its own sensors and plugins; a saved attachment may need simulator-specific support to run.");
    if (!a.s.ardupilot) hint("Unreal: press F4 to manage IMU, GPS/Real GPS, altimeter, barometer, magnetometer, airspeed, DVL, force-torque, RGB/depth/RGBD, segmentation, bounding-box, thermal, wide-angle and logical cameras, image-based optical flow, CPU/GPU LiDAR, logical audio, environmental field probes with CSV/JSON datasets, contact, Touch duration events and optical tactile sensors. F4 can select managed IMU, GNSS, magnetometer, barometer, airspeed, a LiDAR range cell and downward optical flow for PX4; routing is opt-in and keeps the 4 ms flight exchange. Optical flow requires PX4 SENS_FLOW_ROT=0. Other readings stay in the simulation. Camera triggers support manual, scheduled and synchronized capture. F4 imports supported standalone SDF sensor and system-plugin definitions, including audio batches, and reports missing model bindings or unsupported fields. F4 can record typed measurements, image bytes and point clouds; close the panel to keep recording, or Stop recording to finish the file. Image capture and GPU LiDAR require GPU rendering.");
}
void reviewSelection(App& a) {
    auto& s = a.s;
    if (a.simOnly) heading("Install Xovium Sim", "Only the Cessna stack and its dependencies will be installed.");
    else heading("Review & install", "Check the destination and plan. Start downloading will install your selection and create the runtime scripts.");
    section("INSTALL LOCATION");
    ui::SetNextItemWidth(std::max(180.f, ui::GetContentRegionAvail().x - 108));
    if (ui::InputText("##prefix", s.prefix.data(), s.prefix.size())) { a.previewOk = false; a.prefixEdited = true; }
    ui::SameLine(); if (ui::Button("Browse...##prefix")) a.choosePath(2);
    hint("Select or create an empty installation folder. Software goes directly into this folder. Moving an existing installation uses --cli --relocate.");
    ui::SetNextItemWidth(220); if (ui::SliderInt("Build jobs", &s.jobs, 1, 32)) a.previewOk = false;
    if (a.simOnly) {
        section("XOVIUM SIM");
        line("GitHub sources", "Xovium-Tech/xovium-sim and Xovium-Tech/dynamic-terrain-headless");
        line("Autopilot", std::string("PX4 ") + s.px4().version + " SITL");
        line("Aircraft", "RC Cessna");
        line("World", "Dynamic Terrain with automatic tile downloads");
        line("Display", a.simViewer ? "Headless and Unreal Engine 5.6" : "Headless");
        if (a.simViewer) line("Engine", s.hasEngine() ? "Reuse installed engine" : s.archive.data());
        return;
    }
    line("Space estimate", std::to_string(s.diskBudgetGiB()) + " GiB for a fresh installation; custom assets need extra space");
    section("SELECTION");
    line("Execution mode", "SITL");
    if (s.cloudTarget()) line("Fly-through clouds", s.cloudSummary());
    if (s.ardupilot ? s.apHarmonic || s.apJetty : s.gazebo()) line("Gazebo Real GPS", gpsLabels[s.gpsMode()]);
    if (s.ardupilot) {
        line("Autopilot", "ArduPilot 4.6.3");
        std::string selected = "Native SITL";
        if (s.apHarmonic) selected += ", Gazebo Harmonic";
        if (s.apJetty) selected += ", Gazebo Jetty";
        line("Simulators", selected);
        line("World", "SITL airfield");
        line("Default vehicle", apModels[s.apModel]);
        line("Catapult launch", s.apCatapult ? "Enabled for Cessna on arming" : "Disabled");
    } else {
        line("Autopilot", std::string("PX4 ") + s.px4().version);
        if (s.jetty && s.px4().jetty == 1) line("Jetty compatibility", "PX4 source will be modified to support this simulator.");
        std::string chosen;
        auto add = [&](bool yes, const char* text) { if (yes) { if (!chosen.empty()) chosen += ", "; chosen += text; } };
        add(s.jetty,"Jetty"); add(s.harmonic,"Harmonic"); add(s.sih,"Lightweight simulation"); add(s.flightgear,"FlightGear");
        add(s.unreal,"UE 5.6.1"); add(s.isaacPhysx,"Isaac Sim (PhysX)");
        line("Simulators", chosen);
        if (s.gazebo()) line("Gazebo backend", s.backend == 0 ? "Jetty" : "Harmonic");
        if (s.gazebo()) line("Gazebo camera", s.gazeboCamera == 0 ? "Enhanced" :
                             s.wetCover ? "Realistic with rain (12 mm/h)" : "Realistic");
        line("Catapult launch", s.catapult ? "Enabled for Cessna aircraft on arming" : "Disabled");
        if (s.gazebo()) line("Gazebo battery", s.battery.summary());
        line("Shared world", sharedWorlds[s.shared.world]);
        if (s.unreal && s.shared.world == 1)
            line("Buildings and LiDAR", s.sceneEnabled() ? sceneModes[s.sceneMode] : "Off");
        line("Shared model", sharedModels[s.shared.model]);
        if (s.shared.model == 2) {
            line("Model source", s.shared.modelPath.data());
            line("Physics adapter", modelAdapters[s.shared.baseModel]);
        }
    }
    std::string tools = s.qgc ? std::string("QGroundControl ") + qgcVersions[s.qgcVersion] : "";
    if (s.router) tools += tools.empty() ? "MAVLink Router" : " / MAVLink Router";
    line("Tools", tools.empty() ? "None" : tools);
    if (s.ros) line("ROS 2", "Jazzy with MAVROS and a dedicated local UDP endpoint");
    if (s.router) {
        line("Router input / QGC", std::to_string(s.routerPorts[0]) + " / " + std::to_string(s.routerPorts[1]) + " UDP");
        line("App telemetry / commands", std::to_string(s.routerPorts[2]) + " / " + std::to_string(s.routerPorts[3]) + " UDP (primary app)");
    }
}
void reviewPage(App& a) {
    if (a.cloudsOnly) {
        heading("Update clouds only", "Apply these cloud settings to the installed 3D simulators. Other wizard selections will stay unchanged.");
        line("Installation", a.s.prefix.data());
        line("Fly-through clouds", a.s.cloudSummary());
        hint("Close simulator sessions and Unreal Editor before updating. Disabling clouds keeps the installed renderers.");
    } else if (a.unrealOnly) {
        heading("Update Unreal only", "Rebuild the installed Unreal integration and apply the terrain setting. Other wizard selections will be ignored.");
        line("Installation", a.s.prefix.data());
        line("World", "Dynamic terrain");
        line("Buildings and LiDAR", a.s.sceneEnabled() ? sceneModes[a.s.sceneMode] : "Off");
        if (a.s.sceneEnabled()) hint("Streams nearby cells in flight. Allow 3 GiB for the initial survey, packages and flight cache.");
        else hint("Previously downloaded maps will be kept.");
        hint("Close the simulator and Unreal Editor before updating.");
    } else reviewSelection(a);
    ui::Dummy({0, 10});
    if (a.worker.running()) ui::TextColored(accent, "Checking the installation plan...");
    else if (a.previewOk) ui::TextColored(green, "Plan validated. Ready to proceed.");
    else ui::TextColored(amber, "Validate the plan before starting.");
    ui::BeginDisabled(a.worker.running() || a.picker.running() || a.modelsBusy()); if (ui::Button("Validate plan")) a.launch(Job::Preview); ui::EndDisabled();
    if (!a.worker.output.empty()) {
        if (ui::CollapsingHeader("Installation plan / validation details", a.previewOk ? ImGuiTreeNodeFlags_None : ImGuiTreeNodeFlags_DefaultOpen)) logs(a, 170);
    }
    if (!a.unrealOnly && !a.cloudsOnly) hint("Existing managed components are retained. System package changes request your Linux password here in the installer. Large simulator downloads may take a while.");
}
void runPage(App& a) {
    const bool removing = a.job == Job::Remove;
    const bool running = a.worker.running();
    const bool okay = !running && a.worker.status == 0;
    heading(running ? (removing ? "Removing the installation" : "Installing your workspace") : okay ? (removing ? "Software removed" : "Your workspace is ready") : a.worker.stopping ? "Installation stopped" : "Operation needs attention",
            running ? "Live output is shown below. Completed components are recorded so you can resume after an interruption." : okay ? "The installer kit stays here for future changes and maintenance." : "Read the last error below. You can return to the selection and retry.");
    if (running) {
        ui::TextColored(accent, "%s", a.worker.stopping ? "Stopping the installer; waiting for its processes..." : a.auth.pending() ? "Waiting for your system password" : a.stage.c_str());
        ui::ProgressBar(-static_cast<float>(GetTime()), {-1, 6}, "");
    } else if (okay && !removing) {
        ui::TextColored(green, "Run a simulator from:");
        if (a.simOnly) {
            ui::TextWrapped("%s/scripts/run.sh xovium-sim --headless", a.s.prefix.data());
            if (a.simViewer) ui::TextWrapped("%s/scripts/run.sh xovium-sim --unreal", a.s.prefix.data());
            hint("Add --takeoff for an automatic PX4 takeoff.");
        } else ui::TextWrapped("%s/scripts/run.sh", a.s.prefix.data());
        if (ui::Button("Open installed folder")) openUrl(a.s.prefix.data());
    }
    ui::Dummy({0, 8}); logs(a, std::max(160.f, ui::GetContentRegionAvail().y - 85));
    hint(("Full log: " + a.logPath.string()).c_str());
}
void clearPassword(App& a) {
    a.password.clear();
    if (!ui::GetCurrentContext()) return;
    auto& context = *ui::GetCurrentContext();
    auto& state = context.InputTextState;
    if (a.passwordWidget && state.ID == a.passwordWidget) {
        if (context.ActiveId == a.passwordWidget) ui::ClearActiveID();
        for (auto* buffer : {&state.TextA, &state.TextToRevertTo, &state.CallbackTextBackup}) {
            wipeSecret(buffer->Data, static_cast<size_t>(buffer->Capacity));
            buffer->clear();
        }
        wipeSecret(&state.Stb->undostate, sizeof(state.Stb->undostate));
        state.ID = 0; state.TextLen = 0;
    }
    auto& deactivated = context.InputTextDeactivatedState;
    if (a.passwordWidget && deactivated.ID == a.passwordWidget) {
        wipeSecret(deactivated.TextA.Data, static_cast<size_t>(deactivated.TextA.Capacity));
        deactivated.ClearFreeMemory();
    }
}
void authenticationPanel(App& a) {
    const bool incoming = a.auth.pending() && a.shownAuthRequest != a.auth.requestId();
    if (incoming) {
        clearPassword(a); a.shownAuthRequest = a.auth.requestId(); a.authVisible = true;
        ui::OpenPopup("System package permission");
    }
    ui::SetNextWindowPos(ui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, {.5f, .5f});
    ui::SetNextWindowSize({560, 0}, ImGuiCond_Always);
    if (ui::BeginPopupModal("System package permission", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        if (!a.auth.pending()) {
            clearPassword(a); a.authVisible = false; ui::CloseCurrentPopup();
        } else {
            ui::TextWrapped("Enter your Linux account password to allow system package changes.");
            ui::TextWrapped("%s", a.auth.prompt().c_str());
            ui::Dummy({0, 8});
            if (ui::IsWindowAppearing()) ui::SetKeyboardFocusHere();
            ui::SetNextItemWidth(-1);
            const bool enter = ui::InputText("##system-password", a.password.bytes.data(), a.password.bytes.size(),
                ImGuiInputTextFlags_Password | ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_NoUndoRedo);
            a.passwordWidget = ui::GetItemID();
            if (enter && !a.password.bytes[0]) ui::SetKeyboardFocusHere(-1);
            hint("Your password goes to sudo. It is never saved in settings or logs. This panel stays open until you respond.");
            ui::Dummy({0, 8});
            const bool hasPassword = a.password.bytes[0] != 0;
            ui::BeginDisabled(!hasPassword);
            const bool confirm = primary("Authorize", {170, 40}); ui::EndDisabled();
            ui::SameLine(); const bool cancel = ui::Button("Cancel", {130, 40}) || ui::IsKeyPressed(ImGuiKey_Escape);
            if ((enter || confirm) && hasPassword) {
                a.auth.answer(a.password.bytes.data()); clearPassword(a); a.authVisible = false; ui::CloseCurrentPopup();
            } else if (cancel) {
                a.auth.cancel(); clearPassword(a); a.authVisible = false; ui::CloseCurrentPopup();
            }
        }
        ui::EndPopup();
    }
    if (a.authVisible && !a.auth.pending()) { clearPassword(a); a.authVisible = false; }
}

void managePage(App& a) {
    heading("Manage installation", "Remove software installed by this kit while keeping the installer itself.");
    line("Managed location", a.defaultsPrefix);
    hint("Removal deletes the managed simulation folders, runtime data and owned package dependencies. Review the removal plan first. Existing unrelated system packages are retained.");
    ui::Dummy({0, 18});
    ui::BeginDisabled(a.worker.running() || a.picker.running() || a.modelsBusy()); if (ui::Button("Uninstall", {200, 40})) a.launch(Job::RemovePreview); ui::EndDisabled();
    if (a.job == Job::RemovePreview) {
        if (!a.worker.output.empty()) logs(a, 230);
        ui::BeginDisabled(!a.removalReady || a.worker.running() || a.modelsBusy());
        ui::Checkbox("Remove the managed software and its runtime data", &a.removeConfirmed);
        ui::EndDisabled();
        ui::BeginDisabled(!a.removalReady || !a.removeConfirmed || a.worker.running() || a.modelsBusy());
        if (ui::Button("Uninstall software", {200, 42})) a.launch(Job::Remove);
        ui::EndDisabled();
    }
}

void theme() {
    ui::StyleColorsDark(); auto& s = ui::GetStyle();
    s.WindowPadding = {24, 24}; s.FramePadding = {12, 9}; s.ItemSpacing = {12, 10};
    s.WindowRounding = 0; s.ChildRounding = 8; s.FrameRounding = 5; s.PopupRounding = 6;
    s.GrabRounding = 4; s.ScrollbarRounding = 5; s.WindowBorderSize = 0;
    s.Colors[ImGuiCol_WindowBg] = {0.065f, 0.080f, 0.105f, 1};
    s.Colors[ImGuiCol_ChildBg] = {0.078f, 0.095f, 0.125f, 1};
    s.Colors[ImGuiCol_Text] = {0.91f, 0.93f, 0.97f, 1};
    s.Colors[ImGuiCol_TextDisabled] = muted;
    s.Colors[ImGuiCol_FrameBg] = {0.12f, 0.15f, 0.20f, 1};
    s.Colors[ImGuiCol_Button] = {0.14f, 0.18f, 0.24f, 1};
    s.Colors[ImGuiCol_ButtonHovered] = {0.20f, 0.28f, 0.38f, 1};
    s.Colors[ImGuiCol_Header] = {0.12f, 0.23f, 0.34f, 1};
    s.Colors[ImGuiCol_HeaderHovered] = {0.17f, 0.29f, 0.41f, 1};
    s.Colors[ImGuiCol_CheckMark] = accent;
    s.Colors[ImGuiCol_Separator] = {0.18f, 0.23f, 0.29f, 1};
    s.Colors[ImGuiCol_Border] = {0.18f, 0.23f, 0.29f, 1};
}

void draw(App& a) {
    const float width = static_cast<float>(GetScreenWidth()), height = static_cast<float>(GetScreenHeight());
    ui::SetNextWindowPos({0, 0}); ui::SetNextWindowSize({width, height});
    ui::Begin("Xovium", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
    ui::BeginChild("sidebar", {214, 0}, ImGuiChildFlags_None);
    ui::TextColored(accent, "X O V I U M"); hint("INSTALLER  /  0.4.0"); ui::Dummy({0, 30});
    const char* steps[] = {"Execution mode", "Autopilot", "Simulators", "Worlds", "Models", "Sensors", "Review & install"};
    for (int i = 0; i < 7; ++i) {
        const std::string label = std::to_string(i + 1) + "   " + steps[i];
        ui::BeginDisabled(a.worker.running() || a.picker.running() || a.modelsBusy() || i > a.furthest || a.step == 7);
        if (ui::Selectable(label.c_str(), a.step == i, 0, {0, 34})) a.navigate(i);
        ui::EndDisabled();
    }
    ui::SetCursorPosY(std::max(ui::GetCursorPosY() + 24, height - 265));
    ui::Separator(); hint("Choose your autopilot\nand simulator."); ui::Dummy({0, 10});
    ui::BeginDisabled(a.worker.running() || a.picker.running() || a.modelsBusy()); if (ui::Button("Manage installation", {195, 38})) a.manage(); ui::EndDisabled();
    ui::Dummy({0, 12}); hint("raylib 5.5\nImGui 1.92.5 docking\nrlImGui Raylib_5_5");
    ui::EndChild(); ui::SameLine();
    ui::BeginGroup();
    ui::BeginChild("page", {0, height - 124}, ImGuiChildFlags_Borders);
    switch (a.step) {
    case 0:
        heading("Choose an execution mode", "Choose where the autopilot runs before selecting its software."); section("EXECUTION MODE");
        if (ui::Selectable("SITL     /     Software in the loop", a.s.sitl, 0, {0, 62})) a.s.sitl = true;
        hint("Run the autopilot on this computer. Select its software version on the next page.");
        ui::Dummy({0, 24}); ui::BeginDisabled(); ui::Selectable("HITL     /     Coming later", false, 0, {0, 62}); ui::EndDisabled();
        hint("Hardware in the loop uses firmware on the flight controller. This installer currently supports SITL only."); break;
    case 1:
        heading("Which autopilot will you use?", "Select the autopilot for your SITL workspace.");
        section("AUTOPILOT");
        if (ui::Selectable("PX4", a.s.autopilot && !a.s.ardupilot, 0, {0, 62})) {
            a.s.autopilot = true; a.s.ardupilot = false; a.previewOk = false;
        }
        hint("The same pinned PX4 source is shared by all selected simulators.");
        ui::Dummy({0, 20});
        if (ui::Selectable("ArduPilot 4.6.3", a.s.ardupilot, 0, {0, 62})) {
            a.s.autopilot = true; a.s.ardupilot = true; a.previewOk = false;
        }
        hint("Run Plane, Rover and Copter in native SITL or with Gazebo Harmonic and Jetty. Existing PX4 installations are retained.");
        if (a.s.sitl && a.s.autopilot && !a.s.ardupilot) {
            section("SITL SOFTWARE VERSION");
            ui::SetNextItemWidth(340);
            if (ui::BeginCombo("PX4 version", a.s.px4().version)) {
                for (int i = 0; i < IM_ARRAYSIZE(px4Releases); ++i) {
                    std::string label = px4Releases[i].version;
                    if (i == 0) label += " (kit default)";
                    if (ui::Selectable(label.c_str(), a.s.px4Version == i)) { a.s.selectPx4(i); a.previewOk = false; }
                }
                ui::EndCombo();
            }
            hint("Stable releases with Harmonic or Jetty support. Unsupported simulator choices are cleared when changing PX4.");
            if (!a.installedPx4.empty() && a.installedPx4 != a.s.px4().version)
                hint(("This workspace uses PX4 " + a.installedPx4 + ". Uninstall the managed workspace before installing a different PX4 version.").c_str());
        }
        break;
    case 2: simulators(a); break;
    case 3: worldsPage(a); break;
    case 4: modelsPage(a); break;
    case 5: sensorsPage(a); break;
    case 6: reviewPage(a); break;
    case 7: runPage(a); break;
    case 8: managePage(a); break;
    }
    if (!a.error.empty()) { ui::Dummy({0, 14}); ui::PushStyleColor(ImGuiCol_Text, amber); ui::TextWrapped("%s", a.error.c_str()); ui::PopStyleColor(); }
    ui::EndChild(); ui::Dummy({0, 9});
    bool busy = a.worker.running() || a.picker.running() || a.modelsBusy();
    ui::BeginDisabled(busy || a.step == 0);
    if (ui::Button(a.step >= 7 ? "← Selection" : "← Back", {145, 42})) {
        if (a.step >= 7) a.returnToSelection(); else a.back();
    }
    ui::EndDisabled();
    const float available = ui::GetContentRegionAvail().x;
    ui::SameLine(std::max(170.f, available - 205));
    if (a.step < 6) {
        bool enabled = !busy && (a.step != 0 || a.s.sitl) && (a.step != 1 || a.s.autopilot);
        const bool sim = a.step == 2 && !a.s.ardupilot && a.simTab;
        if (sim) enabled = enabled && std::string(a.s.px4().version).rfind("1.16.", 0) == 0 &&
                           (!a.simViewer || a.s.archive[0] || a.s.hasEngine());
        else if (a.step == 2 && !a.s.ardupilot) enabled = enabled && a.s.any() && (!a.s.isaac() || a.s.license) && (!a.s.unreal || a.s.archive[0] || a.s.hasEngine());
        if (a.step == 4 && !a.s.ardupilot) enabled = enabled && (a.s.shared.model != 2 || a.s.shared.modelPath[0]);
        ui::BeginDisabled(!enabled); if (primary(sim ? "Review Xovium Sim →" : a.step == 5 ? "Review selection →" : "Continue →", {205, 42})) a.navigate(sim ? 6 : a.step + 1); ui::EndDisabled();
    } else if (a.step == 6) {
        ui::BeginDisabled(busy || !a.previewOk || a.reviewed != a.planKey());
        if (primary(a.simOnly ? "Install Xovium Sim" : a.cloudsOnly ? "Update clouds" : a.unrealOnly ? "Update Unreal" : "Start downloading", {205, 42})) a.launch(Job::Install);
        ui::EndDisabled();
    } else if (a.step == 7 && busy) {
        ui::BeginDisabled(a.worker.stopping);
        if (ui::Button("Stop installation", {205, 42})) ui::OpenPopup("Stop this operation?");
        ui::EndDisabled();
    }
    if (ui::BeginPopupModal("Stop this operation?", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ui::TextUnformatted("The current operation will be interrupted.\nCompleted components remain recorded for resume or uninstall.");
        if (ui::Button("Keep running")) ui::CloseCurrentPopup();
        ui::SameLine();
        if (ui::Button("Stop operation")) { a.worker.cancel(); ui::CloseCurrentPopup(); }
        ui::EndPopup();
    }
    if (a.closeRequested) { ui::OpenPopup("Installation is running"); a.closeRequested = false; }
    if (ui::BeginPopupModal("Installation is running", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ui::TextUnformatted("Keep this window open until the operation finishes,\nor request a stop and wait for cleanup.");
        if (ui::Button("Keep open")) ui::CloseCurrentPopup();
        ui::SameLine();
        if (ui::Button("Stop and wait")) { a.worker.cancel(); ui::CloseCurrentPopup(); }
        ui::EndPopup();
    }
    if (a.editorCloseRequested) { ui::OpenPopup("Model editor is open"); a.editorCloseRequested = false; }
    if (ui::BeginPopupModal("Model editor is open", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ui::TextUnformatted("Save your changes and close Xovium Model Editor first.\nThe installer will refresh the model library when it closes.");
        if (ui::Button("Keep installer open")) ui::CloseCurrentPopup();
        if (!a.modelEditor.running()) ui::CloseCurrentPopup();
        ui::EndPopup();
    }
    authenticationPanel(a);
    ui::EndGroup(); ui::End();
}

int main(int argc, char** argv) {
    App app;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--kit" && i + 1 < argc) app.kit = fs::absolute(argv[++i]);
        else { std::fprintf(stderr, "Unknown GUI option: %s\n", arg.c_str()); return 2; }
    }
    if (app.kit.empty() || !fs::is_regular_file(app.kit / "backend/wizard.py")) { std::fprintf(stderr, "Run the kit's install.sh.\n"); return 2; }
    if (!std::getenv("DISPLAY") && !std::getenv("WAYLAND_DISPLAY")) { std::fprintf(stderr, "A desktop display is required for the wizard. Use install.sh --cli for terminal installation.\n"); return 1; }
    setenv("XOVIUM_KIT_ROOT", app.kit.c_str(), 1);
    setenv("SUDO_ASKPASS", (app.kit / "app/askpass.sh").c_str(), 1);
    SetTraceLogLevel(LOG_WARNING);
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT | FLAG_WINDOW_ALWAYS_RUN);
    InitWindow(1160, 850, "Xovium Installer 0.4.0");
    if (!IsWindowReady()) return 1;
    try {
        app.auth.start();
        setenv("XOVIUM_AUTH_SOCKET", app.auth.endpoint().c_str(), 1);
        setenv("XOVIUM_AUTH_PID", std::to_string(getpid()).c_str(), 1);
    } catch (const std::exception& e) { std::fprintf(stderr, "%s\n", e.what()); CloseWindow(); return 1; }
    SetWindowMinSize(980, 700); SetExitKey(KEY_NULL); SetTargetFPS(60);
    rlImGuiBeginInitImGui();
    auto& io = ui::GetIO(); io.IniFilename = nullptr; io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    const char* font = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf";
    if (fs::is_regular_file(font)) {
        bodyFont = io.Fonts->AddFontFromFileTTF(font, 17);
        titleFont = io.Fonts->AddFontFromFileTTF(font, 29);
    } else { ImFontConfig cfg; cfg.SizePixels = 18; bodyFont = io.Fonts->AddFontDefault(&cfg); titleFont = bodyFont; }
    io.FontDefault = bodyFont;
    theme(); rlImGuiEndInitImGui();
    app.defaults();
    while (true) {
        if (WindowShouldClose()) {
            if (app.modelEditor.running()) app.editorCloseRequested = true;
            else if (app.worker.running() && (app.job == Job::Install || app.job == Job::Remove)) app.closeRequested = true;
            else break;
        }
        app.poll();
        BeginDrawing(); ClearBackground({16, 20, 27, 255}); rlImGuiBegin(); draw(app); rlImGuiEnd(); EndDrawing();
    }
    app.auth.cancel(); clearPassword(app);
    rlImGuiShutdown(); CloseWindow(); return 0;
}
