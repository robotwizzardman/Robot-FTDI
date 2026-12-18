#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <dshow.h>
#include <mmsystem.h>
#elif defined(__linux__)
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <linux/videodev2.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <regex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <opencv2/opencv.hpp>
#include <GLFW/glfw3.h>

#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif

#include "imgui.h"
#include "imgui_internal.h"
#include "mouth_geometry.hpp"
#include "ftdi_connection.hpp"
#include "single_instance.hpp"
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"

namespace fs = std::filesystem;

static constexpr float PI_F = 3.14159265358979323846f;

// GUI-side limits mirrored from the current kinematics.
static constexpr float GUI_NECK_LIMIT      = 30.0f;  // deg
static constexpr float GUI_EYE_LIMIT       = float(EYE_INPUT_LIMIT);  // scaled to the measured travel
static constexpr float GUI_LIP_LIMIT       = static_cast<float>(LIP_LIMIT);  // deg
static constexpr float GUI_JAW_PITCH_LIMIT = 20.0f;  // deg; above ~24 deg the jaw linkage IK turns back
static constexpr float GUI_JAW_SLIDE_LIMIT = float(JAW_SLIDE_INPUT_LIMIT);  // scaled to the measured travel
static uint16_t selectedDebugAxes=0; // bit a = axis a selected; Ctrl+click selects several
static int selectedPreset=-1;

static constexpr float HANDLE_HALO_RADIUS = 22.0f;

enum class EyeMode : int
{
    Independent = 0,
    Coupled     = 1,
    Inverted    = 2
};

struct PoseState
{
    // Oczy
    EyeMode eye_mode = EyeMode::Independent;
    float eye_left_yaw  = 0.0f;
    float eye_right_yaw = 0.0f;
    float eye_pitch     = 0.0f;

    // Twarz - lips
    float lip_left_up    = 0.0f;
    float lip_left_down  = 0.0f;
    float lip_right_up   = 0.0f;
    float lip_right_down = 0.0f;

    // Twarz - corners
    float corner_left_x  = static_cast<float>(mouth_geometry::neutralX());
    float corner_left_y  = 0.0f;
    float corner_right_x = -static_cast<float>(mouth_geometry::neutralX());
    float corner_right_y = 0.0f;

    // Twarz - jaw
    float jaw_pitch = 0.0f;
    float jaw_slide_left = 0.0f;
    float jaw_slide_right = 0.0f;

    // Szyja / glowa - roll, pitch, yaw [deg]
    float neck_bottom_roll  = 0.0f;
    float neck_bottom_pitch = 0.0f;
    float neck_bottom_yaw   = 0.0f;

    float neck_top_roll  = 0.0f;
    float neck_top_pitch = 0.0f;
    float neck_top_yaw   = 0.0f;
};


static float remainingAxis(float other, float limit)
{
    if (!std::isfinite(other)) return 0.0f;
    return std::sqrt(std::max(0.0f, limit * limit - other * other));
}

static void constrainDisk(float& x, float& y, float limit)
{
    if (!std::isfinite(x)) x = 0;
    if (!std::isfinite(y)) y = 0;
    const float length = std::hypot(x, y);
    if (length > limit) { x *= limit / length; y *= limit / length; }
}

static void constrainCorners(PoseState& pose)
{
    mouth_geometry::constrain(pose.corner_left_x, pose.corner_left_y);
    float mirrored = -pose.corner_right_x;
    mouth_geometry::constrain(mirrored, pose.corner_right_y);
    pose.corner_right_x = -mirrored;
}

static void constrainPose(PoseState& pose, bool applyTravel = true)
{
    auto finite = [](float value) { return std::isfinite(value) ? value : 0.0f; };
    pose.eye_pitch = std::clamp(finite(pose.eye_pitch), -GUI_EYE_LIMIT, GUI_EYE_LIMIT);
    const float yawLimit = remainingAxis(pose.eye_pitch, GUI_EYE_LIMIT);
    pose.eye_left_yaw = std::clamp(finite(pose.eye_left_yaw), -yawLimit, yawLimit);
    pose.eye_right_yaw = std::clamp(finite(pose.eye_right_yaw), -yawLimit, yawLimit);
    if (pose.eye_mode == EyeMode::Coupled) pose.eye_right_yaw = pose.eye_left_yaw;
    if (pose.eye_mode == EyeMode::Inverted) pose.eye_right_yaw = -pose.eye_left_yaw;
    constrainDisk(pose.neck_bottom_roll, pose.neck_bottom_pitch, GUI_NECK_LIMIT);
    constrainCorners(pose);
    for(float* lip : {&pose.lip_left_up,&pose.lip_left_down,&pose.lip_right_up,&pose.lip_right_down})
        *lip=std::clamp(finite(*lip),-GUI_LIP_LIMIT,GUI_LIP_LIMIT);
    pose.jaw_pitch=std::clamp(finite(pose.jaw_pitch),-GUI_JAW_PITCH_LIMIT,GUI_JAW_PITCH_LIMIT);
    pose.jaw_slide_left=std::max(0.0f,finite(pose.jaw_slide_left));
    pose.jaw_slide_right=std::max(0.0f,finite(pose.jaw_slide_right));
    (void)applyTravel; // slide is scaled to the measured travel in MotionControl, not clipped here
    pose.jaw_slide_left=std::min(pose.jaw_slide_left,GUI_JAW_SLIDE_LIMIT);
    pose.jaw_slide_right=std::min(pose.jaw_slide_right,GUI_JAW_SLIDE_LIMIT);
}

struct MeasuredOrientation
{
    // Placeholder values until IMUs are connected.
    float head_roll  = 0.0f;
    float head_pitch = 0.0f;
    float head_yaw   = 0.0f;

    float neck_roll  = 0.0f;
    float neck_pitch = 0.0f;
    float neck_yaw   = 0.0f;
};

struct GLTexture
{
    GLuint id = 0;
    int width = 0;
    int height = 0;

    void destroy()
    {
        if (id != 0)
        {
            glDeleteTextures(1, &id);
            id = 0;
        }
        width = 0;
        height = 0;
    }
};

static ImTextureID imguiTextureId(GLuint id)
{
    return (ImTextureID)(intptr_t)id;
}

static bool uploadRgbaTexture(GLTexture& texture, const cv::Mat& rgba)
{
    if (rgba.empty() || rgba.channels() != 4)
        return false;

    if (texture.id == 0)
        glGenTextures(1, &texture.id);

    glBindTexture(GL_TEXTURE_2D, texture.id);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);

    if (texture.width == rgba.cols && texture.height == rgba.rows)
    {
        glTexSubImage2D(
            GL_TEXTURE_2D, 0, 0, 0,
            rgba.cols, rgba.rows,
            GL_RGBA, GL_UNSIGNED_BYTE, rgba.data);
    }
    else
    {
        glTexImage2D(
            GL_TEXTURE_2D, 0, GL_RGBA,
            rgba.cols, rgba.rows, 0,
            GL_RGBA, GL_UNSIGNED_BYTE, rgba.data);

        texture.width = rgba.cols;
        texture.height = rgba.rows;
    }

    glBindTexture(GL_TEXTURE_2D, 0);
    return true;
}

static bool uploadCvMat(GLTexture& texture, const cv::Mat& src)
{
    if (src.empty())
        return false;

    cv::Mat rgba;

    if (src.channels() == 4)
        cv::cvtColor(src, rgba, cv::COLOR_BGRA2RGBA);
    else if (src.channels() == 3)
        cv::cvtColor(src, rgba, cv::COLOR_BGR2RGBA);
    else if (src.channels() == 1)
        cv::cvtColor(src, rgba, cv::COLOR_GRAY2RGBA);
    else
        return false;

    return uploadRgbaTexture(texture, rgba);
}

static bool loadImageTexture(const std::string& path, GLTexture& texture)
{
    const cv::Mat image = cv::imread(path, cv::IMREAD_UNCHANGED);

    if (image.empty())
    {
        std::cerr << "Nie mozna wczytac obrazu: " << path << '\n';
        return false;
    }

    return uploadCvMat(texture, image);
}

struct CameraFocusState
{
    bool connected = false;
    bool rangeKnown = false;
    bool manualSupported = false;
    bool autoSupported = false;
    bool focusValid = false;
    bool autoValid = false;
    bool autofocus = false;
    bool pending = false;
    bool autoPending = false;
    int minimum = 0;
    int maximum = 0;
    int step = 1;
    int value = 0;
    std::string error;
};

static int quantizeFocus(int value, const CameraFocusState& state)
{
    const double step = std::max(1, state.step);
    const double position = std::round((static_cast<double>(value) - state.minimum) / step);
    const double last = std::floor((static_cast<double>(state.maximum) - state.minimum) / step);
    return static_cast<int>(state.minimum + std::clamp(position, 0.0, last) * step);
}

static CameraFocusState queryFocusRange(int index)
{
    CameraFocusState state;
#ifdef _WIN32
    ICreateDevEnum* devices = nullptr;
    IEnumMoniker* enumeration = nullptr;
    if (SUCCEEDED(CoCreateInstance(CLSID_SystemDeviceEnum, nullptr, CLSCTX_INPROC_SERVER,
                                  IID_ICreateDevEnum, reinterpret_cast<void**>(&devices))))
    {
        if (devices->CreateClassEnumerator(CLSID_VideoInputDeviceCategory, &enumeration, 0) == S_OK)
        {
            IMoniker* moniker = nullptr;
            for (int current = 0; enumeration->Next(1, &moniker, nullptr) == S_OK; ++current)
            {
                if (current == index)
                {
                    IBaseFilter* filter = nullptr;
                    IAMCameraControl* control = nullptr;
                    if (SUCCEEDED(moniker->BindToObject(nullptr, nullptr, IID_IBaseFilter, reinterpret_cast<void**>(&filter))))
                    {
                        if (SUCCEEDED(filter->QueryInterface(IID_IAMCameraControl, reinterpret_cast<void**>(&control))))
                        {
                            long low, high, step, defaultValue, capabilities;
                            if (SUCCEEDED(control->GetRange(CameraControl_Focus, &low, &high, &step, &defaultValue, &capabilities)) && high >= low)
                            {
                                state.rangeKnown = true;
                                state.minimum = low;
                                state.maximum = high;
                                state.step = std::max(1L, step);
                                state.manualSupported = (capabilities & CameraControl_Flags_Manual) && high > low;
                                state.autoSupported = (capabilities & CameraControl_Flags_Auto) != 0;
                            }
                            control->Release();
                        }
                        filter->Release();
                    }
                    moniker->Release();
                    break;
                }
                moniker->Release();
            }
            enumeration->Release();
        }
        devices->Release();
    }
#elif defined(__linux__)
    const int fd = ::open(("/dev/video" + std::to_string(index)).c_str(), O_RDWR | O_NONBLOCK);
    if (fd >= 0)
    {
        v4l2_queryctrl query{};
        query.id = V4L2_CID_FOCUS_ABSOLUTE;
        if (ioctl(fd, VIDIOC_QUERYCTRL, &query) == 0 && !(query.flags & V4L2_CTRL_FLAG_DISABLED))
        {
            state.rangeKnown = true;
            state.minimum = query.minimum;
            state.maximum = query.maximum;
            state.step = std::max(1, query.step);
            state.manualSupported = query.maximum > query.minimum;
        }
        query = {};
        query.id = V4L2_CID_FOCUS_AUTO;
        state.autoSupported = ioctl(fd, VIDIOC_QUERYCTRL, &query) == 0 && !(query.flags & V4L2_CTRL_FLAG_DISABLED);
        ::close(fd);
    }
#endif
    return state;
}

class CameraWorker
{
public:
    explicit CameraWorker(int index) : index_(index) {}
    ~CameraWorker() { stop(); }

    void start()
    {
        if (running_.exchange(true))
            return;
        if (thread_.joinable())
            thread_.join(); // a previous capture that ended by itself (camera lost)

        thread_ = std::thread(&CameraWorker::run, this);
    }

    void stop()
    {
        running_ = false;
        if (thread_.joinable())
            thread_.join();
    }

    bool getLatest(cv::Mat& out)
    {
        std::lock_guard<std::mutex> lock(mutex_);

        if (latest_.empty())
            return false;

        latest_.copyTo(out);
        return true;
    }

    int index() const { return index_; }

    CameraFocusState focusState()
    {
        std::lock_guard<std::mutex> lock(focusMutex_);
        return focus_;
    }

    bool rotated180() const { return rotated180_; }
    void setRotated180(bool value) { rotated180_ = value; }
    // Saved autofocus state (-1 = not set): applied whenever the camera (re)connects.
    int desiredAutofocus()
    {
        std::lock_guard<std::mutex> lock(focusMutex_);
        return desiredAuto_;
    }
    void restoreAutofocus(int enabled)
    {
        std::lock_guard<std::mutex> lock(focusMutex_);
        desiredAuto_ = enabled < 0 ? -1 : (enabled ? 1 : 0);
    }

    void setAutofocus(bool enabled)
    {
        std::lock_guard<std::mutex> lock(focusMutex_);
        desiredAuto_ = enabled ? 1 : 0;
        requestedAuto_ = enabled ? 1 : 0;
        focus_.pending = true;
        focus_.autoPending = true;
    }

    void setFocus(int value)
    {
        std::lock_guard<std::mutex> lock(focusMutex_);
        requestedFocus_ = quantizeFocus(value, focus_);
        focus_.value = requestedFocus_;
        focusRequested_ = true;
        focus_.pending = true;
    }

private:
    void updateFocus(cv::VideoCapture& camera, bool poll)
    {
        int autoRequest, focusRequest;
        bool setManual;
        CameraFocusState state;
        {
            std::lock_guard<std::mutex> lock(focusMutex_);
            state = focus_;
            autoRequest = requestedAuto_;
            focusRequest = requestedFocus_;
            setManual = focusRequested_;
            requestedAuto_ = -1;
            focusRequested_ = false;
        }
        const bool changed = autoRequest >= 0 || setManual;
        if (!poll && !changed) return;
        if (changed) state.error.clear();
#ifdef _WIN32
        if (autoRequest >= 0 && !camera.set(cv::CAP_PROP_AUTOFOCUS, autoRequest))
            state.error = "Kamera odrzuciła zmianę autofocusa";
#else
        if (autoRequest == 1)
        {
            // V4L2: after a manual focus the camera resumes autofocus only when the
            // control is toggled off and on again (as when the device is reopened).
            camera.set(cv::CAP_PROP_AUTOFOCUS, 0);
            if (!camera.set(cv::CAP_PROP_AUTOFOCUS, 1))
                state.error = "Kamera odrzuciła zmianę autofocusa";
        }
        else if (autoRequest == 0)
        {
            // V4L2 only stops the autofocus algorithm and the lens finishes its move.
            // Writing the current position back holds it at once, like DirectShow,
            // which switches to manual together with a position.
            if (!camera.set(cv::CAP_PROP_AUTOFOCUS, 0))
                state.error = "Kamera odrzuciła zmianę autofocusa";
            else if (state.rangeKnown)
            {
                const double focus = camera.get(cv::CAP_PROP_FOCUS);
                if (std::isfinite(focus) && focus >= state.minimum && focus <= state.maximum)
                    camera.set(cv::CAP_PROP_FOCUS, focus);
            }
        }
#endif

        if (state.autoSupported)
        {
            const double automatic = camera.get(cv::CAP_PROP_AUTOFOCUS);
#ifdef _WIN32
            // DirectShow returns CameraControlFlags, not a boolean (manual = 2).
            state.autoValid = automatic == 1 || automatic == 2 || automatic == 3;
            if (state.autoValid) state.autofocus = (static_cast<int>(automatic) & CameraControl_Flags_Auto) != 0;
#else
            state.autoValid = automatic == 0 || automatic == 1;
            if (state.autoValid) state.autofocus = automatic == 1;
#endif
        }
        if (setManual)
        {
            if ((state.autoSupported && (!state.autoValid || state.autofocus)) ||
                !camera.set(cv::CAP_PROP_FOCUS, focusRequest))
                state.error = "Kamera odrzuciła ręczną ostrość";
        }
        if (state.rangeKnown)
        {
            const double focus = camera.get(cv::CAP_PROP_FOCUS);
            state.focusValid = std::isfinite(focus) && focus >= state.minimum && focus <= state.maximum;
            if (state.focusValid) state.value = static_cast<int>(std::lround(focus));
        }
        if (autoRequest >= 0 && state.autoValid && state.autofocus != (autoRequest != 0))
            state.error = "Autofocus nie potwierdził zmiany";
        {
            std::lock_guard<std::mutex> lock(focusMutex_);
            state.pending = requestedAuto_ >= 0 || focusRequested_;
            state.autoPending = requestedAuto_ >= 0;
            if (focusRequested_) state.value = requestedFocus_;
            focus_ = state;
        }
    }

    void run()
    {
        try { capture(); }
        catch (const std::exception& error)
        {
            std::lock_guard<std::mutex> lock(focusMutex_);
            focus_.connected = false;
            focus_.pending = false;
            focus_.error = std::string("Błąd kamery: ") + error.what();
        }
        running_ = false;
    }

    void capture()
    {
#ifdef _WIN32
        struct ComScope
        {
            HRESULT result = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
            ~ComScope() { if (SUCCEEDED(result)) CoUninitialize(); }
        } comScope;
        constexpr int backend = cv::CAP_DSHOW;
#elif defined(__linux__)
        constexpr int backend = cv::CAP_V4L2;
#else
        constexpr int backend = cv::CAP_ANY;
#endif
        // One capture session; a lost or missing camera ends it. CameraReconnector
        // restarts all cameras together (as at startup) when a camera is plugged in.
        captureSession(backend);
    }

    void markDisconnected(const char* message)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_.release();
        }
        std::lock_guard<std::mutex> lock(focusMutex_);
        focus_ = {};
        focus_.error = message;
    }

    // Returns false when the camera could not be opened or was lost.
    bool captureSession(int backend)
    {
        CameraFocusState initial = queryFocusRange(index_);
        cv::VideoCapture camera(index_, backend);
        if (!camera.isOpened() && backend != cv::CAP_ANY)
        {
            camera.open(index_, cv::CAP_ANY);
            initial = {};
            initial.error = "Tryb awaryjny: regulacja ostrości niedostępna";
        }

        if (!camera.isOpened())
        {
            markDisconnected("Kamera niedostępna");
            return false;
        }

        camera.set(cv::CAP_PROP_FRAME_WIDTH, 640.0);
        camera.set(cv::CAP_PROP_FRAME_HEIGHT, 480.0);
#ifdef __linux__
        if (camera.getBackendName() == "V4L2") camera.set(cv::CAP_PROP_MODE, 0);
#endif
        initial.connected = true;
        {
            std::lock_guard<std::mutex> lock(focusMutex_);
            focus_ = initial;
            if (desiredAuto_ >= 0)
            {
                requestedAuto_ = desiredAuto_;
                focus_.pending = focus_.autoPending = true;
            }
        }
        updateFocus(camera, true);
        auto lastPoll = std::chrono::steady_clock::now();
        auto lastFrame = lastPoll;

        while (running_)
        {
            const auto now = std::chrono::steady_clock::now();
            const bool poll = now - lastPoll >= std::chrono::milliseconds(200);
            updateFocus(camera, poll);
            if (poll) lastPoll = now;
            cv::Mat frame;

            if (!camera.read(frame) || frame.empty())
            {
                // No frame for 2 s: the camera was unplugged (or hung); reopen it.
                if (now - lastFrame > std::chrono::seconds(2))
                {
                    camera.release();
                    markDisconnected("Kamera odłączona");
                    return false;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
                continue;
            }
            lastFrame = std::chrono::steady_clock::now();

            {
                std::lock_guard<std::mutex> lock(mutex_);
                latest_ = frame.clone();
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }

        camera.release();
        return true;
    }

    int index_ = 0;
    std::atomic<bool> running_{false};
    std::thread thread_;
    std::mutex mutex_;
    cv::Mat latest_;
    std::mutex focusMutex_;
    CameraFocusState focus_;
    int requestedAuto_ = -1;
    int requestedFocus_ = 0;
    bool focusRequested_ = false;
    int desiredAuto_ = -1;
    std::atomic<bool> rotated180_{false};
};

// Camera settings in config.csv: camera_rotate180,<index>,0/1 and camera_autofocus,<index>,0/1.
static void loadCameraConfig(CameraWorker& first, CameraWorker& second)
{
    std::lock_guard<std::mutex> lock(configFileMutex());
    std::ifstream file("config.csv");
    std::string line;
    while (std::getline(file, line))
    {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        std::string kind; int index; double value;
        if (!(row >> kind >> index >> value) || (index != 0 && index != 1)) continue;
        CameraWorker& camera = index == 0 ? first : second;
        if (kind == "camera_rotate180") camera.setRotated180(value != 0);
        if (kind == "camera_autofocus") camera.restoreAutofocus(value != 0 ? 1 : 0);
    }
}

static void saveCameraConfig(CameraWorker& first, CameraWorker& second)
{
    std::lock_guard<std::mutex> lock(configFileMutex());
    std::vector<std::string> rows;
    {
        std::ifstream in("config.csv");
        std::string line;
        while (std::getline(in, line)) if (!guiConfigRow(line)) rows.push_back(line);
    }
    if (rows.empty()) rows.push_back("kind,axis,value");
    std::ofstream out("config.csv");
    out << rows[0] << '\n';
    for (CameraWorker* camera : {&first, &second})
    {
        out << "camera_rotate180," << camera->index() << ',' << (camera->rotated180() ? 1 : 0) << '\n';
        const int automatic = camera->desiredAutofocus();
        if (automatic >= 0) out << "camera_autofocus," << camera->index() << ',' << automatic << '\n';
    }
    for (size_t i = 1; i < rows.size(); ++i) out << rows[i] << '\n';
}

// Number of video capture devices the system lists now (DirectShow / V4L2 order = camera index).
static int countVideoDevices()
{
    int count = 0;
#ifdef _WIN32
    ICreateDevEnum* devices = nullptr;
    IEnumMoniker* enumeration = nullptr;
    if (SUCCEEDED(CoCreateInstance(CLSID_SystemDeviceEnum, nullptr, CLSCTX_INPROC_SERVER,
                                  IID_ICreateDevEnum, reinterpret_cast<void**>(&devices))))
    {
        if (devices->CreateClassEnumerator(CLSID_VideoInputDeviceCategory, &enumeration, 0) == S_OK)
        {
            IMoniker* moniker = nullptr;
            while (enumeration->Next(1, &moniker, nullptr) == S_OK) { ++count; moniker->Release(); }
            enumeration->Release();
        }
        devices->Release();
    }
#elif defined(__linux__)
    for (int i = 0; i < 64; ++i)
        if (::access(("/dev/video" + std::to_string(i)).c_str(), F_OK) == 0) ++count;
#endif
    return count;
}

// Unplugging a camera renumbers the remaining ones, so a single camera cannot simply
// reopen its old index. When a camera is missing and a new device appears, all cameras
// are restarted together in index order, exactly as at application start.
class CameraReconnector
{
public:
    CameraReconnector(CameraWorker& first, CameraWorker& second) : cameras_{&first, &second}
    {
        thread_ = std::thread(&CameraReconnector::run, this);
    }
    ~CameraReconnector()
    {
        running_ = false;
        if (thread_.joinable()) thread_.join();
    }

private:
    void run()
    {
#ifdef _WIN32
        const HRESULT com = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
#endif
        using Clock = std::chrono::steady_clock;
        int countAtRestart = countVideoDevices();
        auto restartedAt = Clock::now();
        while (running_)
        {
            for (int i = 0; i < 20 && running_; ++i)
                std::this_thread::sleep_for(std::chrono::milliseconds(50)); // check once a second
            if (!running_) break;
            int connected = 0;
            for (CameraWorker* camera : cameras_) connected += camera->focusState().connected ? 1 : 0;
            const int count = countVideoDevices();
            if (count < countAtRestart) countAtRestart = count; // unplugged: the next plug-in counts as new
            const bool missing = connected < int(cameras_.size());
            const bool newDevice = count > countAtRestart;
            // A listed device that does not open is retried at most every 10 s.
            const bool retry = Clock::now() - restartedAt >= std::chrono::seconds(10);
            if (missing && count > connected && (newDevice || retry))
            {
                for (CameraWorker* camera : cameras_) camera->stop();
                for (CameraWorker* camera : cameras_) camera->start();
                countAtRestart = count;
                restartedAt = Clock::now();
            }
        }
#ifdef _WIN32
        if (SUCCEEDED(com)) CoUninitialize();
#endif
    }

    std::array<CameraWorker*, 2> cameras_;
    std::atomic<bool> running_{true};
    std::thread thread_;
};

struct NamedPreset
{
    std::string name;
    PoseState pose;
};

static std::string sanitizePresetName(std::string name)
{
    name.erase(
        std::remove_if(
            name.begin(), name.end(),
            [](unsigned char c)
            {
                return c == '"' || c == '\\' || c == '\r' || c == '\n' || c == '\t';
            }),
        name.end());

    while (!name.empty() && std::isspace(static_cast<unsigned char>(name.front())))
        name.erase(name.begin());

    while (!name.empty() && std::isspace(static_cast<unsigned char>(name.back())))
        name.pop_back();

    return name;
}

static bool extractJsonFloat(const std::string& object, const std::string& key, float& value)
{
    const std::string pattern =
        "\"" + key + "\"\\s*:\\s*([-+]?[0-9]+(?:\\.[0-9]*)?(?:[eE][-+]?[0-9]+)?)";

    std::smatch match;

    if (!std::regex_search(object, match, std::regex(pattern)))
        return false;

    try
    {
        value = std::stof(match[1].str());
        return true;
    }
    catch (...)
    {
        return false;
    }
}

static bool extractJsonInt(const std::string& object, const std::string& key, int& value)
{
    const std::string pattern = "\"" + key + "\"\\s*:\\s*(-?[0-9]+)";
    std::smatch match;

    if (!std::regex_search(object, match, std::regex(pattern)))
        return false;

    try
    {
        value = std::stoi(match[1].str());
        return true;
    }
    catch (...)
    {
        return false;
    }
}

static bool extractJsonString(const std::string& object, const std::string& key, std::string& value)
{
    const std::string pattern = "\"" + key + "\"\\s*:\\s*\"([^\"]*)\"";
    std::smatch match;

    if (!std::regex_search(object, match, std::regex(pattern)))
        return false;

    value = match[1].str();
    return true;
}

static std::vector<std::string> extractFlatObjectsFromPresetsArray(const std::string& text)
{
    std::vector<std::string> objects;

    const std::size_t presetsPos = text.find("\"presets\"");
    if (presetsPos == std::string::npos)
        return objects;

    const std::size_t arrayStart = text.find('[', presetsPos);
    if (arrayStart == std::string::npos)
        return objects;

    bool inString = false;
    bool escaped = false;
    int depth = 0;
    std::size_t objectStart = std::string::npos;

    for (std::size_t i = arrayStart + 1; i < text.size(); ++i)
    {
        const char c = text[i];

        if (inString)
        {
            if (escaped)
            {
                escaped = false;
                continue;
            }

            if (c == '\\')
            {
                escaped = true;
                continue;
            }

            if (c == '"')
                inString = false;

            continue;
        }

        if (c == '"')
        {
            inString = true;
            continue;
        }

        if (c == '{')
        {
            if (depth == 0)
                objectStart = i;
            ++depth;
        }
        else if (c == '}')
        {
            if (depth > 0)
            {
                --depth;
                if (depth == 0 && objectStart != std::string::npos)
                {
                    objects.push_back(text.substr(objectStart, i - objectStart + 1));
                    objectStart = std::string::npos;
                }
            }
        }
        else if (c == ']' && depth == 0)
        {
            break;
        }
    }

    return objects;
}

class PresetStore
{
public:
    explicit PresetStore(fs::path filePath) : filePath_(std::move(filePath)) {}

    std::vector<NamedPreset>& presets() { return presets_; }

    bool ensureAndLoad(std::string& status)
    {
        std::error_code ec;
        fs::create_directories(filePath_.parent_path(), ec);

        if (!fs::exists(filePath_))
        {
            presets_.clear();
            if (!save(status))
                return false;

            status = "Utworzono: " + filePath_.string();
            return true;
        }

        return load(status);
    }

    bool load(std::string& status)
    {
        std::ifstream input(filePath_);

        if (!input)
        {
            status = "Nie mozna otworzyc pliku presetow.";
            return false;
        }

        std::ostringstream ss;
        ss << input.rdbuf();

        const auto objects = extractFlatObjectsFromPresetsArray(ss.str());
        std::vector<NamedPreset> loaded;

        for (const std::string& object : objects)
        {
            NamedPreset p;

            if (!extractJsonString(object, "name", p.name))
                continue;

            int mode = 0;
            extractJsonInt(object, "eye_mode", mode);
            mode = std::clamp(mode, 0, 2);
            p.pose.eye_mode = static_cast<EyeMode>(mode);

            extractJsonFloat(object, "eye_left_yaw",  p.pose.eye_left_yaw);
            extractJsonFloat(object, "eye_right_yaw", p.pose.eye_right_yaw);
            extractJsonFloat(object, "eye_pitch",     p.pose.eye_pitch);

            extractJsonFloat(object, "lip_left_up",    p.pose.lip_left_up);
            extractJsonFloat(object, "lip_left_down",  p.pose.lip_left_down);
            extractJsonFloat(object, "lip_right_up",   p.pose.lip_right_up);
            extractJsonFloat(object, "lip_right_down", p.pose.lip_right_down);

            extractJsonFloat(object, "corner_left_x",  p.pose.corner_left_x);
            extractJsonFloat(object, "corner_left_y",  p.pose.corner_left_y);
            extractJsonFloat(object, "corner_right_x", p.pose.corner_right_x);
            extractJsonFloat(object, "corner_right_y", p.pose.corner_right_y);

            extractJsonFloat(object, "jaw_pitch", p.pose.jaw_pitch);
            float legacySlide=0;
            extractJsonFloat(object,"jaw_slide",legacySlide);
            p.pose.jaw_slide_left=p.pose.jaw_slide_right=legacySlide;
            extractJsonFloat(object, "jaw_slide_left",   p.pose.jaw_slide_left);
            extractJsonFloat(object, "jaw_slide_right", p.pose.jaw_slide_right);

            extractJsonFloat(object, "neck_bottom_roll",  p.pose.neck_bottom_roll);
            extractJsonFloat(object, "neck_bottom_pitch", p.pose.neck_bottom_pitch);
            extractJsonFloat(object, "neck_bottom_yaw",   p.pose.neck_bottom_yaw);

            extractJsonFloat(object, "neck_top_roll",  p.pose.neck_top_roll);
            extractJsonFloat(object, "neck_top_pitch", p.pose.neck_top_pitch);
            extractJsonFloat(object, "neck_top_yaw",   p.pose.neck_top_yaw);

            constrainPose(p.pose,false); // Travel limits apply when a preset is selected for motion.
            loaded.push_back(p);
        }

        presets_ = std::move(loaded);
        status = "Wczytano presetow: " + std::to_string(presets_.size());
        return true;
    }

    bool save(std::string& status) const
    {
        std::error_code ec;
        fs::create_directories(filePath_.parent_path(), ec);

        std::ofstream output(filePath_, std::ios::trunc);

        if (!output)
        {
            status = "Nie mozna zapisac pliku presetow.";
            return false;
        }

        output << "{\n";
        output << "  \"presets\": [\n";

        for (std::size_t i = 0; i < presets_.size(); ++i)
        {
            const NamedPreset& p = presets_[i];

            output << "    {\n";
            output << "      \"name\": \"" << p.name << "\",\n";
            output << "      \"eye_mode\": " << static_cast<int>(p.pose.eye_mode) << ",\n";
            output << std::fixed << std::setprecision(6);

            output << "      \"eye_left_yaw\": "  << p.pose.eye_left_yaw  << ",\n";
            output << "      \"eye_right_yaw\": " << p.pose.eye_right_yaw << ",\n";
            output << "      \"eye_pitch\": "     << p.pose.eye_pitch     << ",\n";

            output << "      \"lip_left_up\": "    << p.pose.lip_left_up    << ",\n";
            output << "      \"lip_left_down\": "  << p.pose.lip_left_down  << ",\n";
            output << "      \"lip_right_up\": "   << p.pose.lip_right_up   << ",\n";
            output << "      \"lip_right_down\": " << p.pose.lip_right_down << ",\n";

            output << "      \"corner_left_x\": "  << p.pose.corner_left_x  << ",\n";
            output << "      \"corner_left_y\": "  << p.pose.corner_left_y  << ",\n";
            output << "      \"corner_right_x\": " << p.pose.corner_right_x << ",\n";
            output << "      \"corner_right_y\": " << p.pose.corner_right_y << ",\n";

            output << "      \"jaw_pitch\": " << p.pose.jaw_pitch << ",\n";
            output << "      \"jaw_slide_left\": "   << p.pose.jaw_slide_left   << ",\n";
            output << "      \"jaw_slide_right\": " << p.pose.jaw_slide_right << ",\n";

            output << "      \"neck_bottom_roll\": "  << p.pose.neck_bottom_roll  << ",\n";
            output << "      \"neck_bottom_pitch\": " << p.pose.neck_bottom_pitch << ",\n";
            output << "      \"neck_bottom_yaw\": "   << p.pose.neck_bottom_yaw   << ",\n";

            output << "      \"neck_top_roll\": "  << p.pose.neck_top_roll  << ",\n";
            output << "      \"neck_top_pitch\": " << p.pose.neck_top_pitch << ",\n";
            output << "      \"neck_top_yaw\": "   << p.pose.neck_top_yaw   << "\n";

            output << "    }";
            if (i + 1 < presets_.size())
                output << ",";
            output << "\n";
        }

        output << "  ]\n";
        output << "}\n";

        status = "Zapisano plik presetow.";
        return true;
    }

private:
    fs::path filePath_;
    std::vector<NamedPreset> presets_;
};

static float uiScale()
{
    const ImVec2 size = ImGui::GetIO().DisplaySize;

    if (size.x <= 0.0f || size.y <= 0.0f)
        return 1.0f;

    return std::clamp(std::min(size.x / 1920.0f, size.y / 1080.0f), 0.65f, 1.35f);
}

static float distanceSquared(const ImVec2& a, const ImVec2& b)
{
    const float dx = a.x - b.x;
    const float dy = a.y - b.y;
    return dx * dx + dy * dy;
}

struct ImageCanvasResult
{
    ImVec2 canvasMin{};
    ImVec2 canvasMax{};
    ImVec2 imageMin{};
    ImVec2 imageMax{};
    bool hovered = false;
    bool active = false;
};

static ImageCanvasResult drawTextureCanvas(
    const char* id,
    const GLTexture& texture,
    ImVec2 canvasSize,
    const char* missingText)
{
    ImageCanvasResult result;

    result.canvasMin = ImGui::GetCursorScreenPos();
    result.canvasMax = ImVec2(result.canvasMin.x + canvasSize.x, result.canvasMin.y + canvasSize.y);

    ImGui::InvisibleButton(id, canvasSize);
    result.hovered = ImGui::IsItemHovered();
    result.active  = ImGui::IsItemActive();

    ImDrawList* draw = ImGui::GetWindowDrawList();

    draw->AddRectFilled(result.canvasMin, result.canvasMax, IM_COL32(18, 20, 23, 255), 4.0f);
    draw->AddRect(result.canvasMin, result.canvasMax, IM_COL32(72, 76, 84, 255), 4.0f);

    if (texture.id != 0 && texture.width > 0 && texture.height > 0)
    {
        const float sx = canvasSize.x / static_cast<float>(texture.width);
        const float sy = canvasSize.y / static_cast<float>(texture.height);
        const float scale = std::min(sx, sy);

        const ImVec2 imageSize(texture.width * scale, texture.height * scale);

        result.imageMin = ImVec2(
            result.canvasMin.x + (canvasSize.x - imageSize.x) * 0.5f,
            result.canvasMin.y + (canvasSize.y - imageSize.y) * 0.5f);

        result.imageMax = ImVec2(result.imageMin.x + imageSize.x, result.imageMin.y + imageSize.y);

        draw->AddImage(imguiTextureId(texture.id), result.imageMin, result.imageMax);
    }
    else
    {
        result.imageMin = result.canvasMin;
        result.imageMax = result.canvasMax;

        const ImVec2 textSize = ImGui::CalcTextSize(missingText);
        const ImVec2 textPos(
            result.canvasMin.x + (canvasSize.x - textSize.x) * 0.5f,
            result.canvasMin.y + (canvasSize.y - textSize.y) * 0.5f);

        draw->AddText(textPos, IM_COL32(170, 170, 170, 255), missingText);
    }

    return result;
}

static void drawRedHandle(ImDrawList* draw, const ImVec2& p, float scale, bool active = false)
{
    const float halo = HANDLE_HALO_RADIUS * scale;
    const float core = (active ? 11.0f : 9.0f) * scale;

    draw->AddCircleFilled(p, halo, IM_COL32(255, 100, 150, 115));
    draw->AddCircleFilled(p, core, IM_COL32(245, 45, 62, 255));
    draw->AddCircle(p, core + 1.5f * scale, IM_COL32(255, 180, 195, 255), 0, 1.5f * scale);
}

static bool inputFloatClamped(
    const char* label,
    float& value,
    float minValue,
    float maxValue,
    const char* format = "%.2f")
{
    if (ImGui::InputFloat(label, &value, 0.0f, 0.0f, format))
    {
        const float entered = value;
        value = std::isfinite(value) ? std::clamp(value, minValue, maxValue) : 0.0f;
        if (entered != value)
            if (auto* edit = ImGui::GetInputTextState(ImGui::GetItemID()))
                edit->ReloadUserBufAndSelectAll();
        return true;
    }

    return false;
}

static void readonlyFloat(const char* label, float& value)
{
    ImGui::InputFloat(label, &value, 0.0f, 0.0f, "%.2f", ImGuiInputTextFlags_ReadOnly);
}

static bool drawEyeCamera(
    const char* id, const char* title, const GLTexture& cameraTexture,
    float& yaw, float& pitch, ImVec2 size)
{
    ImGui::TextUnformatted(title);
    const auto canvas = drawTextureCanvas(id, cameraTexture, size, u8"Brak sygnału z kamery");
    const float scale = uiScale();
    const ImVec2 center((canvas.imageMin.x + canvas.imageMax.x) * 0.5f,
                        (canvas.imageMin.y + canvas.imageMax.y) * 0.5f);
    const float radius = HANDLE_HALO_RADIUS * scale * 5.0f;
    bool changed = false;
    if (canvas.active && ImGui::IsMouseDown(ImGuiMouseButton_Left))
    {
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        yaw = (mouse.x - center.x) / radius * GUI_EYE_LIMIT;
        pitch = -(mouse.y - center.y) / radius * GUI_EYE_LIMIT;
        constrainDisk(yaw, pitch, GUI_EYE_LIMIT);
        changed = true;
    }
    auto* draw = ImGui::GetWindowDrawList();
    draw->AddCircle(center, radius, IM_COL32(255, 120, 155, 180), 96, 1.5f * scale);
    const ImVec2 point(center.x + yaw / GUI_EYE_LIMIT * radius, center.y - pitch / GUI_EYE_LIMIT * radius);
    draw->AddLine(ImVec2(point.x - 18 * scale, point.y), ImVec2(point.x + 18 * scale, point.y), IM_COL32(255, 55, 70, 255), 2 * scale);
    draw->AddLine(ImVec2(point.x, point.y - 18 * scale), ImVec2(point.x, point.y + 18 * scale), IM_COL32(255, 55, 70, 255), 2 * scale);
    drawRedHandle(draw, point, scale, canvas.active);
    return changed;
}


// Returns true when a saved camera setting (autofocus, rotation) changed.
static bool drawCameraFocus(CameraWorker& camera, float width, float height)
{
    bool changed = false;
    ImGui::PushID(camera.index());
    const CameraFocusState state = camera.focusState();
    ImGui::BeginChild("focus_controls", ImVec2(width, height), false);
    ImGui::Text("Kamera %d", camera.index() + 1);
    ImGui::BeginDisabled(!state.connected || !state.autoSupported || state.pending);
    if (state.autoValid && state.autofocus)
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.08f, 0.45f, 0.26f, 1.0f));
    const float halfWidth = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
    const char* label = !state.autoValid ? "Autofocus: ?" : state.autofocus ? "Autofocus: ON" : "Autofocus: OFF";
    if (ImGui::Button(label, ImVec2(halfWidth, 0))) {camera.setAutofocus(!state.autoValid || !state.autofocus);changed = true;}
    if (state.autoValid && state.autofocus) ImGui::PopStyleColor();
    ImGui::EndDisabled();
    ImGui::SameLine();
    const bool rotated = camera.rotated180();
    if (rotated) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.08f, 0.45f, 0.26f, 1.0f));
    if (ImGui::Button(rotated ? "Obrót 180°: ON" : "Obrót 180°: OFF", ImVec2(-1, 0))) {camera.setRotated180(!rotated);changed = true;}
    if (rotated) ImGui::PopStyleColor();
    ImGui::TextUnformatted("Ostrość");
    const bool automatic = state.autoSupported && (!state.autoValid || state.autofocus);
    ImGui::BeginDisabled(!state.connected || !state.manualSupported || automatic || state.autoPending);
    int focus = state.value;
    const float sliderHeight = std::max(40.0f, height - 240.0f * uiScale());
    const float sliderWidth = 48.0f * uiScale();
    ImGui::SetCursorPosX(std::max(0.0f, (width - sliderWidth) * 0.5f));
    if (ImGui::VSliderInt("##focus", ImVec2(sliderWidth, sliderHeight), &focus,
                         state.minimum, std::max(state.minimum + 1, state.maximum), "", ImGuiSliderFlags_AlwaysClamp))
        camera.setFocus(focus);
    ImGui::EndDisabled();
    if (state.focusValid) ImGui::Text("%d [%d..%d]", state.value, state.minimum, state.maximum);
    else ImGui::TextDisabled("Brak odczytu");
    if (automatic && state.focusValid) ImGui::TextWrapped("Odczyt sterownika (AF)");
    if (!state.manualSupported && state.connected) ImGui::TextWrapped("Brak ręcznej regulacji");
    if (!state.autoSupported && state.connected) ImGui::TextWrapped("Brak obsługi autofocusa");
    if (state.pending) ImGui::TextDisabled("Ustawianie...");
    if (!state.error.empty()) ImGui::TextWrapped("%s", state.error.c_str());
    ImGui::EndChild();
    ImGui::PopID();
    return changed;
}

static void drawEyesTab(PoseState& pose, const GLTexture& camera1, const GLTexture& camera2,
                        CameraWorker& worker1, CameraWorker& worker2)
{
    const float scale = uiScale();
    const ImVec2 avail = ImGui::GetContentRegionAvail();

    const float gap = 14.0f * scale;
    const float controlWidth = 160.0f * scale;
    // Height of everything except the camera images (titles, mode row, value table),
    // measured in the previous frame, so the tab fits without scrolling.
    static float reserve = 170.0f * scale;
    const float startY = ImGui::GetCursorScreenPos().y;
    const float cameraWidth = std::max(1.0f, std::min({720.0f * scale,
        (avail.x - 3.0f * gap - 2.0f * controlWidth) * 0.5f, (avail.y - reserve) * 0.75f}));
    const float cameraHeight = cameraWidth * 4.0f / 3.0f;
    static bool swapped = false;
    const float totalWidth = cameraWidth * 2 + controlWidth * 2 + gap * 3;
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + std::max(0.0f, (avail.x - totalWidth) * 0.5f));
    if (drawCameraFocus(swapped ? worker2 : worker1, controlWidth, cameraHeight + ImGui::GetTextLineHeightWithSpacing()))
        saveCameraConfig(worker1, worker2);
    ImGui::SameLine(0, gap);
    ImGui::BeginGroup();
    float leftYaw = pose.eye_left_yaw;
    float leftPitch = pose.eye_pitch;

    const bool leftChanged = drawEyeCamera(
        "##camera_left", "Lewe oko", swapped ? camera2 : camera1,
        leftYaw, leftPitch, ImVec2(cameraWidth, cameraHeight));
    ImGui::EndGroup();

    ImGui::SameLine(0.0f, gap);

    ImGui::BeginGroup();
    float rightYaw = pose.eye_right_yaw;
    float rightPitch = pose.eye_pitch;

    const bool rightChanged = drawEyeCamera(
        "##camera_right", "Prawe oko", swapped ? camera1 : camera2,
        rightYaw, rightPitch, ImVec2(cameraWidth, cameraHeight));
    ImGui::EndGroup();
    ImGui::SameLine(0, gap);
    if (drawCameraFocus(swapped ? worker1 : worker2, controlWidth, cameraHeight + ImGui::GetTextLineHeightWithSpacing()))
        saveCameraConfig(worker1, worker2);

    if (leftChanged)
    {
        if (pose.eye_mode == EyeMode::Independent)
        {
            const float limit = remainingAxis(pose.eye_right_yaw, GUI_EYE_LIMIT);
            leftPitch = std::clamp(leftPitch, -limit, limit);
        }
        pose.eye_pitch = leftPitch;

        switch (pose.eye_mode)
        {
            case EyeMode::Independent:
                pose.eye_left_yaw = leftYaw;
                break;
            case EyeMode::Coupled:
                pose.eye_left_yaw = leftYaw;
                pose.eye_right_yaw = leftYaw;
                break;
            case EyeMode::Inverted:
                pose.eye_left_yaw = leftYaw;
                pose.eye_right_yaw = -leftYaw;
                break;
        }
    }

    if (rightChanged)
    {
        if (pose.eye_mode == EyeMode::Independent)
        {
            const float limit = remainingAxis(pose.eye_left_yaw, GUI_EYE_LIMIT);
            rightPitch = std::clamp(rightPitch, -limit, limit);
        }
        pose.eye_pitch = rightPitch;

        switch (pose.eye_mode)
        {
            case EyeMode::Independent:
                pose.eye_right_yaw = rightYaw;
                break;
            case EyeMode::Coupled:
                pose.eye_left_yaw = rightYaw;
                pose.eye_right_yaw = rightYaw;
                break;
            case EyeMode::Inverted:
                pose.eye_right_yaw = rightYaw;
                pose.eye_left_yaw = -rightYaw;
                break;
        }
    }

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    int mode = static_cast<int>(pose.eye_mode);

    ImGui::TextUnformatted("Tryb:");
    ImGui::SameLine();
    if (ImGui::RadioButton(u8"Niezależny", mode == 0)) mode = 0;
    ImGui::SameLine();
    if (ImGui::RadioButton(u8"Sprzężony", mode == 1)) mode = 1;
    ImGui::SameLine();
    if (ImGui::RadioButton(u8"Odwrócony", mode == 2)) mode = 2;

    pose.eye_mode = static_cast<EyeMode>(mode);
    if (pose.eye_mode == EyeMode::Coupled) pose.eye_right_yaw = pose.eye_left_yaw;
    if (pose.eye_mode == EyeMode::Inverted) pose.eye_right_yaw = -pose.eye_left_yaw;
    ImGui::SameLine(0, 32.0f * scale);
    ImGui::Checkbox("Zamień", &swapped);
    ImGui::SameLine();
    ImGui::TextDisabled(swapped ? "L: kamera 2 / P: kamera 1" : "L: kamera 1 / P: kamera 2");

    ImGui::Spacing();

    if (ImGui::BeginTable("eye_values", 3, ImGuiTableFlags_SizingStretchSame))
    {
        ImGui::TableNextColumn();
        ImGui::TextUnformatted("Lewe oko - yaw [deg]");
        ImGui::SetNextItemWidth(-1.0f);
        if (inputFloatClamped("##left_eye_yaw", pose.eye_left_yaw, -remainingAxis(pose.eye_pitch, GUI_EYE_LIMIT), remainingAxis(pose.eye_pitch, GUI_EYE_LIMIT)))
        {
            if (pose.eye_mode == EyeMode::Coupled) pose.eye_right_yaw = pose.eye_left_yaw;
            else if (pose.eye_mode == EyeMode::Inverted) pose.eye_right_yaw = -pose.eye_left_yaw;
        }

        ImGui::TableNextColumn();
        ImGui::TextUnformatted("Prawe oko - yaw [deg]");
        ImGui::SetNextItemWidth(-1.0f);
        if (inputFloatClamped("##right_eye_yaw", pose.eye_right_yaw, -remainingAxis(pose.eye_pitch, GUI_EYE_LIMIT), remainingAxis(pose.eye_pitch, GUI_EYE_LIMIT)))
        {
            if (pose.eye_mode == EyeMode::Coupled) pose.eye_left_yaw = pose.eye_right_yaw;
            else if (pose.eye_mode == EyeMode::Inverted) pose.eye_left_yaw = -pose.eye_right_yaw;
        }

        ImGui::TableNextColumn();
        ImGui::TextUnformatted("Wspólny pitch [deg]");
        ImGui::SetNextItemWidth(-1.0f);
        const float pitchLimit = remainingAxis(std::max(std::abs(pose.eye_left_yaw), std::abs(pose.eye_right_yaw)), GUI_EYE_LIMIT);
        inputFloatClamped("##eye_pitch", pose.eye_pitch, -pitchLimit, pitchLimit);

        ImGui::EndTable();
    }
    reserve = std::max(0.0f, ImGui::GetItemRectMax().y - startY - cameraHeight + 1.0f);
}

static ImVec2 normalizedToImage(const ImageCanvasResult& canvas, float x, float y)
{
    return ImVec2(
        canvas.imageMin.x + x * (canvas.imageMax.x - canvas.imageMin.x),
        canvas.imageMin.y + y * (canvas.imageMax.y - canvas.imageMin.y));
}

static void drawMouthOverlay(PoseState& pose, const ImageCanvasResult& canvas, int sideMode, int& activeHandle)
{
    auto* draw = ImGui::GetWindowDrawList();
    const float scale = uiScale();
    const float w = std::max(1.0f, canvas.imageMax.x - canvas.imageMin.x);
    const float h = std::max(1.0f, canvas.imageMax.y - canvas.imageMin.y);
    const ImVec2 bases[6] = {
        normalizedToImage(canvas, 0.305f, 0.54f), normalizedToImage(canvas, 0.695f, 0.54f),
        normalizedToImage(canvas, 0.415f, 0.445f), normalizedToImage(canvas, 0.425f, 0.615f),
        normalizedToImage(canvas, 0.585f, 0.445f), normalizedToImage(canvas, 0.575f, 0.615f)
    };
    const bool enabled[6] = {sideMode != 2, sideMode != 1, sideMode != 2, sideMode != 2, sideMode != 1, sideMode != 1};
    static const std::vector<ImVec2> contour = [] {
        std::vector<ImVec2> points;
        for (int i = 0; i < 360; ++i)
        {
            const double angle = i * 2.0 * mouth_geometry::pi / 360.0;
            const double radius = mouth_geometry::rayLimit(angle);
            points.emplace_back(static_cast<float>(radius * std::cos(angle)), static_cast<float>(radius * std::sin(angle)));
        }
        return points;
    }();
    const float pixelsPerMm = std::min(w * 0.012f, h * 0.018f);
    for (int side = 0; side < 2; ++side)
    {
        const float mirror = side == 0 ? 1.0f : -1.0f;
        for (const auto& point : contour)
            draw->PathLineTo(ImVec2(bases[side].x + mirror * point.x * pixelsPerMm, bases[side].y - point.y * pixelsPerMm));
        draw->PathStroke(IM_COL32(130, 175, 210, enabled[side] ? 230 : 70), ImDrawFlags_Closed, 2 * scale);
    }
    float* lips[4] = {&pose.lip_left_up, &pose.lip_left_down, &pose.lip_right_up, &pose.lip_right_down};
    const float lipTravel = h * 0.09f;
    ImVec2 handles[6];
    handles[0] = ImVec2(bases[0].x + (pose.corner_left_x - mouth_geometry::neutralX()) * pixelsPerMm, bases[0].y - pose.corner_left_y * pixelsPerMm);
    handles[1] = ImVec2(bases[1].x + (pose.corner_right_x + mouth_geometry::neutralX()) * pixelsPerMm, bases[1].y - pose.corner_right_y * pixelsPerMm);
    for (int i = 0; i < 4; ++i)
    {
        const ImVec2 base = bases[i + 2];
        draw->AddLine(ImVec2(base.x, base.y - lipTravel), ImVec2(base.x, base.y + lipTravel), IM_COL32(130, 175, 210, 230), 2 * scale);
        handles[i + 2] = ImVec2(base.x, base.y - *lips[i] / GUI_LIP_LIMIT * lipTravel);
    }
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) activeHandle = -1;
    if (canvas.hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
    {
        float best = 26 * 26 * scale * scale;
        activeHandle = -1;
        for (int i = 0; i < 6; ++i)
            if (enabled[i] && distanceSquared(mouse, handles[i]) < best)
            { best = distanceSquared(mouse, handles[i]); activeHandle = i; }
    }
    if (canvas.active && activeHandle >= 0 && enabled[activeHandle])
    {
        if (activeHandle < 2)
        {
            const int side = activeHandle;
            float x = static_cast<float>(mouth_geometry::neutralX()) + (side == 0 ? 1 : -1) * (mouse.x - bases[side].x) / pixelsPerMm;
            float y = -(mouse.y - bases[side].y) / pixelsPerMm;
            mouth_geometry::constrain(x, y);
            if (side == 0) { pose.corner_left_x = x; pose.corner_left_y = y; }
            else { pose.corner_right_x = -x; pose.corner_right_y = y; }
            handles[side] = ImVec2(bases[side].x + (side == 0 ? 1 : -1) * (x - mouth_geometry::neutralX()) * pixelsPerMm, bases[side].y - y * pixelsPerMm);
        }
        else
        {
            *lips[activeHandle - 2] = std::clamp(-(mouse.y - bases[activeHandle].y) / lipTravel, -1.0f, 1.0f) * GUI_LIP_LIMIT;
            handles[activeHandle].y = bases[activeHandle].y - *lips[activeHandle - 2] / GUI_LIP_LIMIT * lipTravel;
        }
    }
    for (int i = 0; i < 6; ++i)
        if (enabled[i]) drawRedHandle(draw, handles[i], scale, activeHandle == i);
}

static void drawJawOverlay(PoseState& pose, const ImageCanvasResult& canvas, int sideMode, int& activeHandle)
{
    ImDrawList* draw = ImGui::GetWindowDrawList();
    const float scale = uiScale();
    const float w = canvas.imageMax.x - canvas.imageMin.x;
    const float h = canvas.imageMax.y - canvas.imageMin.y;
    const ImVec2 slideBase = normalizedToImage(canvas, 0.72f, 0.23f);
    const ImVec2 pivot = normalizedToImage(canvas, 0.72f, 0.40f);
    const float radius = h * 0.29f;
    const float angle = 2.25f + pose.jaw_pitch / GUI_JAW_PITCH_LIMIT * 0.6f;
    const ImVec2 handles[2] = {
        ImVec2(slideBase.x - (sideMode == 1 ? pose.jaw_slide_left : pose.jaw_slide_right) / GUI_JAW_SLIDE_LIMIT * w * 0.18f, slideBase.y),
        ImVec2(pivot.x + std::cos(angle) * radius, pivot.y + std::sin(angle) * radius)
    };
    draw->AddLine(slideBase, ImVec2(slideBase.x - w * 0.18f, slideBase.y), IM_COL32(90, 135, 175, 255), 3.0f * scale);
    draw->PathArcTo(pivot, radius, 1.65f, 2.85f, 48);
    draw->PathStroke(IM_COL32(90, 135, 175, 255), 0, 3.0f * scale);
    draw->AddText(ImVec2(slideBase.x, slideBase.y - 38.0f * scale), IM_COL32(80, 135, 195, 255), "Slide");
    draw->AddText(ImVec2(pivot.x - radius, pivot.y), IM_COL32(80, 135, 195, 255), "Pitch");
    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) activeHandle = -1;
    for (int i = 0; i < 2; ++i)
    {
        if (canvas.hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left) &&
            distanceSquared(ImGui::GetIO().MousePos, handles[i]) < 28.0f * 28.0f * scale * scale)
            activeHandle = i;
        drawRedHandle(draw, handles[i], scale, activeHandle == i);
    }
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    if (activeHandle == 0 && w > 0.0f)
    {
        const float value = std::clamp((slideBase.x - mouse.x) / (w * 0.18f), 0.0f, 1.0f) * GUI_JAW_SLIDE_LIMIT;
        if (sideMode != 2) pose.jaw_slide_left = value;
        if (sideMode != 1) pose.jaw_slide_right = value;
    }
    if (activeHandle == 1)
        pose.jaw_pitch = std::clamp((std::atan2(mouse.y - pivot.y, mouse.x - pivot.x) - 2.25f) / 0.6f, -1.0f, 1.0f) * GUI_JAW_PITCH_LIMIT;
}

static void inputCorner(const char* id, float& value, PoseState& pose)
{
    if (ImGui::InputFloat(id, &value, 0.0f, 0.0f, "%.2f"))
    {
        const float entered = value;
        constrainCorners(pose);
        if (entered != value)
            if (auto* edit = ImGui::GetInputTextState(ImGui::GetItemID()))
                edit->ReloadUserBufAndSelectAll();
    }
}

static void drawFaceInputs(PoseState& pose, int sideMode)
{
    const bool leftEnabled  = sideMode == 0 || sideMode == 1;
    const bool rightEnabled = sideMode == 0 || sideMode == 2;

    if (ImGui::BeginTable("mouth_values", 4, ImGuiTableFlags_SizingStretchSame))
    {
        ImGui::TableNextColumn();
        ImGui::BeginGroup();
        ImGui::TextUnformatted("Lewy róg X");
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::BeginDisabled(!leftEnabled);
        inputCorner("##corner_lx", pose.corner_left_x, pose);
        ImGui::EndDisabled();

        ImGui::EndGroup();
        ImGui::TableNextColumn();
        ImGui::BeginGroup();
        ImGui::TextUnformatted("Lewy róg Y");
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::BeginDisabled(!leftEnabled);
        inputCorner("##corner_ly", pose.corner_left_y, pose);
        ImGui::EndDisabled();

        ImGui::EndGroup();
        ImGui::TableNextColumn();
        ImGui::BeginGroup();
        ImGui::TextUnformatted("Prawy róg X");
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::BeginDisabled(!rightEnabled);
        inputCorner("##corner_rx", pose.corner_right_x, pose);
        ImGui::EndDisabled();

        ImGui::EndGroup();
        ImGui::TableNextColumn();
        ImGui::BeginGroup();
        ImGui::TextUnformatted("Prawy róg Y");
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::BeginDisabled(!rightEnabled);
        inputCorner("##corner_ry", pose.corner_right_y, pose);
        ImGui::EndDisabled();

        ImGui::EndGroup();
        ImGui::TableNextColumn();
        ImGui::BeginGroup();
        ImGui::TextUnformatted("Warga L góra");
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::BeginDisabled(!leftEnabled);
        inputFloatClamped("##lip_lu", pose.lip_left_up, -GUI_LIP_LIMIT, GUI_LIP_LIMIT);
        ImGui::EndDisabled();

        ImGui::EndGroup();
        ImGui::TableNextColumn();
        ImGui::BeginGroup();
        ImGui::TextUnformatted("Warga L dół");
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::BeginDisabled(!leftEnabled);
        inputFloatClamped("##lip_ld", pose.lip_left_down, -GUI_LIP_LIMIT, GUI_LIP_LIMIT);
        ImGui::EndDisabled();

        ImGui::EndGroup();
        ImGui::TableNextColumn();
        ImGui::BeginGroup();
        ImGui::TextUnformatted("Warga P góra");
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::BeginDisabled(!rightEnabled);
        inputFloatClamped("##lip_ru", pose.lip_right_up, -GUI_LIP_LIMIT, GUI_LIP_LIMIT);
        ImGui::EndDisabled();

        ImGui::EndGroup();
        ImGui::TableNextColumn();
        ImGui::BeginGroup();
        ImGui::TextUnformatted("Warga P dół");
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::BeginDisabled(!rightEnabled);
        inputFloatClamped("##lip_rd", pose.lip_right_down, -GUI_LIP_LIMIT, GUI_LIP_LIMIT);
        ImGui::EndDisabled();

        ImGui::EndGroup();
        ImGui::EndTable();
    }
}

static void drawFaceTab(PoseState& pose, const GLTexture& faceTexture, const GLTexture& jawTexture)
{
    static int sideMode = 0; // 0 oba, 1 lewy, 2 prawy
    static int mouthHandle = -1;
    static int jawHandle = -1;
    const float scale = uiScale();
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float imageHeight = std::max(100.0f, avail.y - 240.0f * scale);
    if (ImGui::BeginTable("face_layout", 2, ImGuiTableFlags_SizingStretchSame))
    {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextUnformatted("Twarz / usta");
        const auto faceCanvas = drawTextureCanvas("##face_image", faceTexture,
            ImVec2(ImGui::GetContentRegionAvail().x, imageHeight), "Brak assets/images/twarz.PNG");
        drawMouthOverlay(pose, faceCanvas, 0, mouthHandle);
        ImGui::TableNextColumn();
        ImGui::TextUnformatted("Szczęka");
        const auto jawCanvas = drawTextureCanvas("##jaw_image", jawTexture,
            ImVec2(ImGui::GetContentRegionAvail().x, imageHeight - 45.0f * scale), "Brak assets/images/jaw_sideways.PNG");
        drawJawOverlay(pose, jawCanvas, sideMode, jawHandle);
        ImGui::TextUnformatted("Sterowanie:"); ImGui::SameLine();
        if (ImGui::RadioButton("oba", sideMode == 0)) {sideMode = 0;pose.jaw_slide_right=pose.jaw_slide_left;}
        ImGui::SameLine();
        if (ImGui::RadioButton("lewy", sideMode == 1)) sideMode = 1;
        ImGui::SameLine();
        if (ImGui::RadioButton("prawy", sideMode == 2)) sideMode = 2;
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::Spacing();
        drawFaceInputs(pose, 0);
        ImGui::TableNextColumn();
        ImGui::Spacing();
        if (ImGui::BeginTable("jaw_inputs", 3, ImGuiTableFlags_SizingStretchSame))
        {
            ImGui::TableNextColumn(); ImGui::TextUnformatted("Pitch [deg]");
            ImGui::SetNextItemWidth(-1);
            inputFloatClamped("##jaw_pitch", pose.jaw_pitch, -GUI_JAW_PITCH_LIMIT, GUI_JAW_PITCH_LIMIT);
            ImGui::TableNextColumn(); ImGui::TextUnformatted("Slide lewy [mm]");
            ImGui::SetNextItemWidth(-1);
            ImGui::BeginDisabled(sideMode == 2);
            const float oldLeft = pose.jaw_slide_left;
            inputFloatClamped("##jaw_slide_left", pose.jaw_slide_left, 0, GUI_JAW_SLIDE_LIMIT);
            if (sideMode == 0 && oldLeft != pose.jaw_slide_left) pose.jaw_slide_right = pose.jaw_slide_left;
            ImGui::EndDisabled();
            ImGui::TableNextColumn(); ImGui::TextUnformatted("Slide prawy [mm]");
            ImGui::SetNextItemWidth(-1);
            ImGui::BeginDisabled(sideMode == 1);
            const float oldRight = pose.jaw_slide_right;
            inputFloatClamped("##jaw_slide_right", pose.jaw_slide_right, 0, GUI_JAW_SLIDE_LIMIT);
            if (sideMode == 0 && oldRight != pose.jaw_slide_right) pose.jaw_slide_left = pose.jaw_slide_right;
            ImGui::EndDisabled();
            ImGui::EndTable();
        }
        ImGui::EndTable();
    }
}

static float normalizeRadians(float angle)
{
    while (angle > PI_F) angle -= 2.0f * PI_F;
    while (angle < -PI_F) angle += 2.0f * PI_F;
    return angle;
}

static void drawNeckController(
    const char* id,
    ImVec2 size,
    float& roll,
    float& pitch,
    float& yaw,
    const GLTexture* head = nullptr)
{
    static int activeRing = -1;
    static ImGuiID activeController = 0;

    const float scale = uiScale();
    const ImVec2 min = ImGui::GetCursorScreenPos();
    const ImVec2 max(min.x + size.x, min.y + size.y);

    ImGui::InvisibleButton(id, size);
    const ImGuiID controllerId = ImGui::GetItemID();

    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddRectFilled(min, max, IM_COL32(18, 20, 23, 255), 8.0f * scale);
    draw->AddRect(min, max, IM_COL32(72, 76, 84, 255), 8.0f * scale);

    const ImVec2 center(min.x + size.x * 0.5f, min.y + size.y * 0.50f);
    if (head && head->id && head->width > 0 && head->height > 0)
    {
        const float imageScale = std::min(size.x * 0.62f / head->width, size.y * 0.72f / head->height);
        const ImVec2 half(head->width * imageScale * 0.5f, head->height * imageScale * 0.5f);
        draw->AddImage(imguiTextureId(head->id), ImVec2(center.x - half.x, center.y - half.y), ImVec2(center.x + half.x, center.y + half.y));
    }
    const float baseRadius = std::min(size.x, size.y) * (head ? 0.43f : 0.33f);

    const float radii[3] = { baseRadius, baseRadius * (head ? 1.0f : 0.78f), baseRadius * (head ? 1.0f : 0.56f) };

    // User mapping: upper = roll, left = pitch, lower = yaw.
    const float anchors[3] = { -PI_F * 0.5f, PI_F, PI_F * 0.5f };
    float* values[3] = { &roll, &pitch, &yaw };

    if (!head)
        for (float radius : radii)
            draw->AddCircle(center, radius, IM_COL32(105, 110, 120, 210), 96, 1.5f * scale);
    else
        for (float anchor : anchors)
        {
            draw->PathArcTo(center, baseRadius, anchor - 0.65f, anchor + 0.65f, 40);
            draw->PathStroke(IM_COL32(135, 165, 190, 255), 0, 3.0f * scale);
        }

    ImVec2 handles[3];

    for (int i = 0; i < 3; ++i)
    {
        const float normalized = std::clamp(*values[i] / GUI_NECK_LIMIT, -1.0f, 1.0f);
        const float angle = anchors[i] + normalized * (head ? 0.65f : PI_F * 0.5f);

        handles[i] = ImVec2(
            center.x + std::cos(angle) * radii[i],
            center.y + std::sin(angle) * radii[i]);

        drawRedHandle(draw, handles[i], scale, activeController == controllerId && activeRing == i);
    }

    draw->AddText(ImVec2(center.x - 30.0f * scale, min.y + 14.0f * scale), IM_COL32(225, 225, 225, 255), u8"ROLL α");
    draw->AddText(ImVec2(min.x + 14.0f * scale, center.y - 9.0f * scale), IM_COL32(225, 225, 225, 255), u8"PITCH β");
    draw->AddText(ImVec2(center.x - 28.0f * scale, max.y - 32.0f * scale), IM_COL32(225, 225, 225, 255), u8"YAW γ");

    const ImVec2 mouse = ImGui::GetIO().MousePos;
    const float hitRadius = 22.0f * scale;

    if (ImGui::IsItemHovered() && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
    {
        float bestDistance = hitRadius * hitRadius;
        int best = -1;

        for (int i = 0; i < 3; ++i)
        {
            const float d = distanceSquared(mouse, handles[i]);
            if (d < bestDistance)
            {
                bestDistance = d;
                best = i;
            }
        }

        activeRing = best;
        activeController = controllerId;
    }

    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left))
        activeRing = -1;

    if (activeRing >= 0 && activeController == controllerId && ImGui::IsItemActive())
    {
        const float mouseAngle = std::atan2(mouse.y - center.y, mouse.x - center.x);
        float delta = normalizeRadians(mouseAngle - anchors[activeRing]);
        const float sweep = head ? 0.65f : PI_F * 0.5f;
        delta = std::clamp(delta, -sweep, sweep);
        *values[activeRing] = (delta / sweep) * GUI_NECK_LIMIT;
    }
}

static void drawOrientationInputs(
    const char* tableId,
    const char* title,
    float& roll,
    float& pitch,
    float& yaw,
    bool readOnly, bool circular = false)
{
    ImGui::TextUnformatted(title);

    if (ImGui::BeginTable(tableId, 3, ImGuiTableFlags_SizingStretchSame))
    {
        ImGui::TableNextColumn();
        ImGui::BeginGroup();
        ImGui::TextUnformatted(readOnly ? u8"Α / roll" : u8"α / roll");
        ImGui::SetNextItemWidth(-1.0f);
        if (readOnly) readonlyFloat("##roll", roll);
        else { const float limit = circular ? remainingAxis(pitch, GUI_NECK_LIMIT) : GUI_NECK_LIMIT; inputFloatClamped("##roll", roll, -limit, limit); }

        ImGui::EndGroup();
        ImGui::TableNextColumn();
        ImGui::BeginGroup();
        ImGui::TextUnformatted(readOnly ? u8"Β / pitch" : u8"β / pitch");
        ImGui::SetNextItemWidth(-1.0f);
        if (readOnly) readonlyFloat("##pitch", pitch);
        else { const float limit = circular ? remainingAxis(roll, GUI_NECK_LIMIT) : GUI_NECK_LIMIT; inputFloatClamped("##pitch", pitch, -limit, limit); }

        ImGui::EndGroup();
        ImGui::TableNextColumn();
        ImGui::BeginGroup();
        ImGui::TextUnformatted(readOnly ? u8"Γ / yaw" : u8"γ / yaw");
        ImGui::SetNextItemWidth(-1.0f);
        if (readOnly) readonlyFloat("##yaw", yaw);
        else inputFloatClamped("##yaw", yaw, -GUI_NECK_LIMIT, GUI_NECK_LIMIT);

        ImGui::EndGroup();
        ImGui::EndTable();
    }
}


static void drawBaseJoystick(ImVec2 size, float& roll, float& pitch)
{
    const float scale = uiScale();
    const ImVec2 start = ImGui::GetCursorScreenPos();
    const ImVec2 center(start.x + size.x / 2, start.y + size.y / 2);
    const float radius = std::min(size.x, size.y) * 0.40f;
    ImGui::InvisibleButton("##base_joystick", size);
    if (ImGui::IsItemActive() && ImGui::IsMouseDown(ImGuiMouseButton_Left))
    {
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        roll = (mouse.x - center.x) / radius * GUI_NECK_LIMIT;
        pitch = -(mouse.y - center.y) / radius * GUI_NECK_LIMIT;
        constrainDisk(roll, pitch, GUI_NECK_LIMIT);
    }
    auto* draw = ImGui::GetWindowDrawList();
    for (int degrees = 5; degrees <= 30; degrees += 5)
    {
        const float r = radius * degrees / GUI_NECK_LIMIT;
        draw->AddCircle(center, r, IM_COL32(115, 135, 155, 190), 96, 1.2f * scale);
        char label[8]; std::snprintf(label, sizeof(label), "%d", degrees);
        draw->AddText(ImVec2(center.x + 4 * scale, center.y - r), IM_COL32(155, 175, 195, 255), label);
    }
    draw->AddLine(ImVec2(center.x - radius, center.y), ImVec2(center.x + radius, center.y), IM_COL32(90, 110, 135, 120));
    draw->AddLine(ImVec2(center.x, center.y - radius), ImVec2(center.x, center.y + radius), IM_COL32(90, 110, 135, 120));
    draw->AddText(ImVec2(center.x - radius, center.y + radius + 8 * scale), IM_COL32(205, 215, 225, 255), "Roll →    Pitch ↑");
    drawRedHandle(draw, ImVec2(center.x + roll / GUI_NECK_LIMIT * radius, center.y - pitch / GUI_NECK_LIMIT * radius), scale, ImGui::IsItemActive());
}

static void drawNeckTab(PoseState& pose, MeasuredOrientation& measured, const GLTexture& headTexture, FtdiConnection& connection)
{
    const auto readings = connection.measurements();
    if (readings.head.valid) {
        measured.head_roll = float(readings.head.degrees.x);
        measured.head_pitch = float(readings.head.degrees.y);
        measured.head_yaw = float(readings.head.degrees.z);
    }
    if (readings.neck.valid) {
        measured.neck_roll = float(readings.neck.degrees.x);
        measured.neck_pitch = float(readings.neck.degrees.y);
        measured.neck_yaw = float(readings.neck.degrees.z);
    }
    const float scale = uiScale();
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    if (ImGui::BeginTable("neck_layout", 2, ImGuiTableFlags_SizingStretchSame))
    {
        ImGui::TableNextColumn();
        ImGui::TextUnformatted("Orientacja — góra: roll, lewo: pitch, dół: yaw");
        float& roll = pose.neck_top_roll;
        float& pitch = pose.neck_top_pitch;
        float& yaw = pose.neck_top_yaw;
        drawNeckController("##head_arcs", ImVec2(ImGui::GetContentRegionAvail().x, std::max(100.0f, avail.y - 48.0f * scale)), roll, pitch, yaw, &headTexture);
        ImGui::TableNextColumn();
        ImGui::TextUnformatted("Podstawa szyi — roll / pitch");
        const float controllerSize = std::max(80.0f, std::min({420.0f * scale, ImGui::GetContentRegionAvail().x, avail.y - 390.0f * scale}));
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (ImGui::GetContentRegionAvail().x - controllerSize) * 0.5f);
        drawBaseJoystick(ImVec2(controllerSize, controllerSize), pose.neck_bottom_roll, pose.neck_bottom_pitch);
        ImGui::Spacing();
        drawOrientationInputs("head_target", "Głowa — zadane α β γ", pose.neck_top_roll, pose.neck_top_pitch, pose.neck_top_yaw, false);
        ImGui::BeginDisabled(!readings.head.valid);
        drawOrientationInputs("head_measured", !readings.head.calibrated
            ? "Głowa — kalibracja nie przeprowadzona"
            : !readings.head.valid ? "Głowa — brak poprawnych pomiarów IMU"
            : "Głowa — zmierzone Α Β Γ (head względem neck)", measured.head_roll, measured.head_pitch, measured.head_yaw, true);
        ImGui::EndDisabled();
        if (!readings.head.reason.empty()) ImGui::TextWrapped("%s", readings.head.reason.c_str());
        drawOrientationInputs("neck_target", "Szyja — zadane α β γ", pose.neck_bottom_roll, pose.neck_bottom_pitch, pose.neck_bottom_yaw, false, true);
        ImGui::BeginDisabled(!readings.neck.valid);
        drawOrientationInputs("neck_measured", !readings.neck.calibrated
            ? "Szyja — kalibracja nie przeprowadzona"
            : !readings.neck.valid ? "Szyja — brak poprawnych pomiarów IMU"
            : "Szyja — zmierzone Α Β Γ (neck względem base)", measured.neck_roll, measured.neck_pitch, measured.neck_yaw, true);
        ImGui::EndDisabled();
        if (!readings.neck.reason.empty()) ImGui::TextWrapped("%s", readings.neck.reason.c_str());
        ImGui::EndTable();
    }
}

static int findPresetByName(const std::vector<NamedPreset>& presets, const std::string& name)
{
    for (int i = 0; i < static_cast<int>(presets.size()); ++i)
    {
        if (presets[i].name == name)
            return i;
    }
    return -1;
}

static void copyNameToBuffer(char* buffer, std::size_t size, const std::string& name)
{
    if (size == 0)
        return;
    std::snprintf(buffer, size, "%s", name.c_str());
}

static void drawPresetsTab(PoseState& pose, PresetStore& store, std::string& status)
{
    int& selected = selectedPreset;
    bool keepSelection=false;
    auto actionButton=[&](const char* label,ImVec2 size) {
        bool clicked=ImGui::Button(label,size);
        keepSelection |= ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
        return clicked;
    };
    static char nameBuffer[128] = {};

    const float scale = uiScale();
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float listWidth = std::min(520.0f * scale, avail.x * 0.38f);

    auto& presets = store.presets();
    const ImVec2 origin = ImGui::GetCursorPos();
    ImGui::BeginChild("##preset_edit_panel", ImVec2(avail.x - listWidth - 18.0f * scale, avail.y), false);
    ImGui::TextUnformatted("Zapis pełnej pozycji: oczy, twarz i szyja");
    ImGui::Spacing();
    ImGui::TextUnformatted("Nazwa pozycji");
    ImGui::SetNextItemWidth(std::min(800.0f * scale, ImGui::GetContentRegionAvail().x));
    ImGui::InputText("##preset_name", nameBuffer, sizeof(nameBuffer));
    // Editing the name keeps the selected preset (Nadpisz then renames it).
    keepSelection |= ImGui::IsItemHovered() || ImGui::IsItemActive();

    ImGui::Spacing();

    const ImVec2 actionSize(std::min(280.0f * scale, (ImGui::GetContentRegionAvail().x - 12.0f) * 0.5f), 88.0f * scale);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.02f, 0.38f, 0.62f, 1.0f));
    if (actionButton("Zapisz nowy", actionSize))
    {
        const std::string name = sanitizePresetName(nameBuffer);

        if (name.empty())
            status = "Podaj nazwę pozycji.";
        else if (findPresetByName(presets, name) >= 0)
            status = "Taka nazwa już istnieje. Użyj Nadpisz.";
        else
        {
            presets.push_back({name, pose});
            selected = static_cast<int>(presets.size()) - 1;
            store.save(status);
        }
    }

    ImGui::PopStyleColor();
    ImGui::SameLine();
    ImGui::BeginDisabled(selected < 0 || selected >= static_cast<int>(presets.size()));

    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.55f, 0.39f, 0.04f, 1.0f));
    if (actionButton("Nadpisz", actionSize))
    {
        if (selected >= 0 && selected < static_cast<int>(presets.size()))
        {
            std::string name = sanitizePresetName(nameBuffer);
            if (name.empty())
                name = presets[selected].name;

            const int collision = findPresetByName(presets, name);

            if (collision >= 0 && collision != selected)
                status = "Inny preset ma już taką nazwę.";
            else
            {
                presets[selected].name = name;
                presets[selected].pose = pose;
                copyNameToBuffer(nameBuffer, sizeof(nameBuffer), name);
                store.save(status);
            }
        }
    }

    ImGui::PopStyleColor();
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.64f, 0.12f, 0.17f, 1.0f));
    if (actionButton(u8"Usuń", actionSize))
    {
        if (selected >= 0 && selected < static_cast<int>(presets.size()))
        {
            const std::string removed = presets[selected].name;
            presets.erase(presets.begin() + selected);

            if (presets.empty())
            {
                selected = -1;
                nameBuffer[0] = '\0';
            }
            else
            {
                selected = std::min(selected, static_cast<int>(presets.size()) - 1);
                copyNameToBuffer(nameBuffer, sizeof(nameBuffer), presets[selected].name);
            }

            store.save(status);
            status = "Usunięto: " + removed;
        }
    }

    ImGui::PopStyleColor();
    ImGui::SameLine();
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.08f, 0.43f, 0.24f, 1.0f));
    if (actionButton("Wczytaj", actionSize))
    {
        if (selected >= 0 && selected < static_cast<int>(presets.size()))
        {
            pose = presets[selected].pose;
            constrainPose(pose);
            status = "Wczytano: " + presets[selected].name;
        }
    }

    ImGui::PopStyleColor();
    ImGui::EndDisabled();

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();

    ImGui::TextWrapped("Plik: presets/robot_presets.json");
    ImGui::TextWrapped("Status: %s", status.c_str());

    ImGui::EndChild();
    ImGui::SetCursorPos(ImVec2(origin.x + avail.x - listWidth, origin.y));
    ImGui::BeginChild("##preset_list_panel", ImVec2(listWidth, avail.y), true);
    ImGui::TextUnformatted("Zapisane pozycje");
    ImGui::Separator();
    if (presets.empty()) ImGui::TextDisabled("Brak zapisanych pozycji");
    for (int i = 0; i < static_cast<int>(presets.size()); ++i)
    {
        ImGui::PushID(i);
        if (ImGui::Selectable(presets[i].name.c_str(), selected == i, 0, ImVec2(0, 52.0f * scale)))
        {
            selected = i;
            copyNameToBuffer(nameBuffer, sizeof(nameBuffer), presets[i].name);
        }
        keepSelection |= ImGui::IsItemHovered();
        ImGui::PopID();
    }
    ImGui::EndChild();
    if(ImGui::IsMouseClicked(0) && !keepSelection) selected=-1;
}

static bool manualEyesWindow=false;

// Manual eye homing: one window, the current step described, jog buttons for that step and "next".
static void drawManualEyesWindow(FtdiConnection& connection)
{
    if(!manualEyesWindow) return;
    const float scale=uiScale();
    const auto motion=connection.motionView();
    const bool running=motion.procedure && motion.manualEyes;
    ImGui::SetNextWindowSize(ImVec2(620.0f*scale,0),ImGuiCond_Appearing);
    bool open=true;
    if(!ImGui::Begin(u8"Homing ręczny oczu",&open,ImGuiWindowFlags_NoCollapse|ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::End();
        if(!open) {if(running) connection.cancelManual();manualEyesWindow=false;}
        return;
    }
    static const char* const steps[]={
        u8"Krok 1/5: przesuń poziom każdego oka do pierwszej krawędzi (oko zostanie tam do kroku 5). Potem kliknij Następny krok.",
        u8"Krok 2/5: podnieś piony do górnej krawędzi. Potem kliknij Następny krok.",
        u8"Krok 3/5: opuść piony do dolnej krawędzi. Potem kliknij Następny krok.",
        u8"Program: pauza, piony się zatrzymują...",
        u8"Program: piony jadą na środek zakresu...",
        u8"Program: pauza przed zerowaniem pionów...",
        u8"Program: zerowanie pionów...",
        u8"Krok 4/5: przesuń poziom każdego oka do drugiej krawędzi. Potem kliknij Następny krok.",
        u8"Krok 5/5 - program: pauza, poziomy się zatrzymują...",
        u8"Krok 5/5 - program: poziomy jadą na środek zakresu...",
        u8"Krok 5/5 - program: pauza przed zerowaniem poziomów...",
        u8"Program: zerowanie poziomów...",
        u8"Program: zapis zakresów..."};
    ImGui::PushTextWrapPos(600.0f*scale);
    if(running) ImGui::TextWrapped("%s",steps[std::clamp(motion.stage,0,12)]);
    else ImGui::TextWrapped(u8"Homing ręczny nie jest uruchomiony. %s",motion.message.c_str());
    if(running && !motion.message.empty() && motion.message!="Homing reczny oczu") ImGui::TextWrapped("%s",motion.message.c_str());
    ImGui::PopTextWrapPos();
    ImGui::Separator();
    // Jog: held button -> axis and direction; nothing held -> stop.
    uint16_t axes=0; int direction=0;
    auto jogButton=[&](const char* label,uint16_t mask,int dir) {
        ImGui::PushStyleColor(ImGuiCol_ButtonActive,ImVec4(0.1f,0.65f,0.2f,1));
        ImGui::Button(label,ImVec2(120.0f*scale,50.0f*scale));
        ImGui::PopStyleColor();
        if(ImGui::IsItemActive() && ImGui::IsMouseDown(ImGuiMouseButton_Left)) {axes=mask;direction=dir;}
    };
    const int stage=running?motion.stage:-1;
    if(stage==0 || stage==7) {
        const char* names[2]={"Lewe oko","Prawe oko"};
        const int axis[2]={0,2};
        for(int i=0;i<2;++i) {
            ImGui::PushID(i);
            ImGui::AlignTextToFramePadding();
            ImGui::Text(u8"%s poziom: %.3f",names[i],motion.position[axis[i]]);
            ImGui::SameLine(260.0f*scale);
            jogButton(u8"< Jog -",uint16_t(1u<<axis[i]),-1);ImGui::SameLine();
            jogButton(u8"Jog + >",uint16_t(1u<<axis[i]),1);
            ImGui::PopID();
        }
    }
    if(stage==1 || stage==2) {
        ImGui::AlignTextToFramePadding();
        ImGui::Text(u8"Piony: lewy %.3f, prawy %.3f",motion.position[1],motion.position[3]);
        ImGui::SameLine(260.0f*scale);
        jogButton(u8"W górę",uint16_t((1u<<1)|(1u<<3)),1);ImGui::SameLine();
        jogButton(u8"W dół",uint16_t((1u<<1)|(1u<<3)),-1);
    }
    connection.requestJog(axes,direction>0,direction<0);
    ImGui::Separator();
    ImGui::BeginDisabled(!(stage==0 || stage==1 || stage==2 || stage==7));
    if(ImGui::Button(u8"Następny krok",ImVec2(200.0f*scale,40.0f*scale))) connection.manualNext();
    ImGui::EndDisabled();
    ImGui::SameLine();
    if(running) {if(ImGui::Button("Anuluj",ImVec2(150.0f*scale,40.0f*scale))) connection.cancelManual();}
    else if(ImGui::Button("Zamknij",ImVec2(150.0f*scale,40.0f*scale))) manualEyesWindow=false;
    if(!running) ImGui::Text(u8"Zakres poziomu: lewe %.3f, prawe %.3f; pionu: lewe %.3f, prawe %.3f",
        motion.eyeRange[0],motion.eyeRange[1],motion.eyeVRange[0],motion.eyeVRange[1]);
    ImGui::End();
    if(!open) {if(running) connection.cancelManual();manualEyesWindow=false;}
}

static void drawHomingTab(FtdiConnection& connection)
{
    drawManualEyesWindow(connection);
    const float scale=uiScale();
    const ImVec2 buttonSize(320.0f*scale,40.0f*scale);
    ImGui::TextUnformatted("Ustawienia zapisywane w config.csv. Wpis zatwierdz Enterem.");
    for (const char* title : {"Naciąganie sznurów", "Homing oczu", "Homing szczęki"}) {
        const auto motion=connection.motionView();
        if(std::string(title)=="Naciąganie sznurów") {
            ImGui::BeginDisabled(motion.moving || motion.procedure || motion.jogging);
            const char* labels[]={"Naciąganie JOG", "Odwijanie JOG"};
            for(int phase=0;phase<2;++phase) {
                int pwm=motion.tensionPwm[phase];
                ImGui::SetNextItemWidth(180.0f*scale);
                if(ImGui::InputInt(labels[phase],&pwm,10,100,ImGuiInputTextFlags_EnterReturnsTrue))
                    connection.setTensionPwm(phase,pwm);
                ImGui::SameLine();
                ImGui::PushID(phase);
                double phaseSeconds=motion.tensionPhaseSeconds[phase];
                ImGui::SetNextItemWidth(180.0f*scale);
                if(ImGui::InputDouble("Czas [s]",&phaseSeconds,0.01,0.1,"%.2f",ImGuiInputTextFlags_EnterReturnsTrue))
                    connection.setTensionPhaseSeconds(phase,phaseSeconds);
                ImGui::PopID();
            }
            int cycles=motion.tensionCycles;
            ImGui::SetNextItemWidth(180.0f*scale);
            if(ImGui::InputInt("Liczba cykli",&cycles,1,10,ImGuiInputTextFlags_EnterReturnsTrue))
                connection.setTensionCycles(cycles);
            ImGui::EndDisabled();
        }
        const std::string homingName=title;
        if(homingName=="Homing oczu" || homingName=="Homing szcz\u0119ki") {
            const bool eyes=homingName=="Homing oczu";
            const char* labels[]={"Poziom: JOG pierwszy kierunek", "Poziom: JOG drugi kierunek", "Pion: JOG w gore", "Poziom: czas jazdy w kazdym kierunku [s]", "Pion: czas jazdy w gore [s]", "Pion: zjazd od gornej granicy [deg]", "Pauza po zatrzymaniu [s]", "Limit czasu dojazdu do pozycji [s]", "Posuw: JOG pierwszy kierunek", "Posuw: JOG drugi kierunek", "Posuw: czas jazdy w kazdym kierunku [s]", "Pauza posuwu [s]"};
            ImGui::BeginDisabled(motion.moving || motion.procedure || motion.jogging);
            for(int i=eyes?0:8;i<(eyes?8:12);++i) {
                double value=motion.homing[i];
                ImGui::SetNextItemWidth(180.0f*scale);
                if(ImGui::InputDouble(labels[i],&value,0,0,"%.2f",ImGuiInputTextFlags_EnterReturnsTrue)) connection.setHoming(i,value);
            }
            ImGui::EndDisabled();
        }
        ImGui::BeginDisabled(!motion.connected || motion.moving || motion.procedure || motion.jogging);
        if(ImGui::Button(title, buttonSize)) {
            const std::string name=title;
            connection.requestHoming(name=="Homing oczu"?MotionControl::Mode::Eyes:name=="Homing szczęki"?MotionControl::Mode::Jaw:MotionControl::Mode::Tension);
        }
        // Eyes: manual homing next to the automatic one (window, the user jogs to each end).
        if(std::string(title)=="Homing oczu") {
            ImGui::SameLine();
            if(ImGui::Button(u8"Homing ręczny oczu",buttonSize)) {connection.requestManualEyes();manualEyesWindow=true;}
        }
        ImGui::EndDisabled();
        ImGui::Spacing();
        ImGui::Separator();
    }
    ImGui::TextWrapped("%s",connection.motionView().message.c_str());
}

static void drawCalibrationTab(FtdiConnection& connection)
{
    static int projection = 0;
    static std::array<magnetometer::Plot, 3> plots{};
    static std::uint64_t revision = 0;
    connection.copyPlots(plots, revision);
    const auto state = connection.calibration();
    const bool online = connection.snapshot().state == FtdiConnection::State::Online;
    const float scale = uiScale();
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float gap = 24.0f * scale;
    const float leftWidth = (avail.x - gap) * 0.62f;
    const char* names[] = {"xy", "yz", "zx"};
    const char* titles[] = {"IMU_base", "IMU_neck", "IMU_head"};
    ImGui::BeginChild("##calibration_actions", ImVec2(leftWidth, avail.y), false);
    const ImVec2 buttonSize(std::min(leftWidth - 12.0f, 950.0f * scale),
        std::max(28.0f, std::min(80.0f * scale, (avail.y - 290.0f * scale) / 5.0f)));
    ImGui::BeginDisabled(!state.ready || state.fitting || !online || (!state.selected[0] && !state.selected[1] && !state.selected[2]));
    const ImVec4 recordingColor = state.recording ? ImVec4(0.08f, 0.48f, 0.23f, 1)
        : state.complete ? ImVec4(0.65f, 0.13f, 0.16f, 1) : ImGui::GetStyleColorVec4(ImGuiCol_Button);
    ImGui::PushStyleColor(ImGuiCol_Button, recordingColor);
    if (ImGui::Button("Zbieranie punktów kalibracyjnych", buttonSize)) connection.toggleRecording();
    ImGui::PopStyleColor();
    ImGui::EndDisabled();
    ImGui::Spacing();
    ImGui::PushStyleColor(ImGuiCol_Button, state.canFit() ? ImGui::GetStyleColorVec4(ImGuiCol_Button) : ImVec4(0.30f, 0.30f, 0.30f, 1));
    ImGui::BeginDisabled(!state.canFit());
    if (ImGui::Button("Reewaluacja macierzy soft/hard iron", buttonSize)) connection.reevaluate();
    ImGui::EndDisabled();
    ImGui::PopStyleColor();
    ImGui::TextUnformatted(state.recording ? "Zbieranie" : state.complete ? "Zakończono: 20000/20000" : "Zbieranie wstrzymane");
    for (int i = 0; i < 3; ++i) {
        if (i) ImGui::SameLine();
        ImGui::Text("%s: %u/20000", titles[i], state.count[i]);
    }
    int index = static_cast<int>(state.index);
    if (state.full) ImGui::Text("Nadpisywanie: %u/20000", state.index);
    ImGui::BeginDisabled(!state.full || state.recording || state.fitting);
    ImGui::SetNextItemWidth(220.0f * scale);
    if (ImGui::InputInt("Indeks nadpisywania", &index)) connection.setIndex(static_cast<unsigned>(std::clamp(index, 0, 19999)));
    ImGui::EndDisabled();
    ImGui::BeginDisabled(!state.ready || state.recording || state.fitting);
    if (ImGui::Button("Wyczyść zaznaczone")) connection.clearSelected();
    ImGui::EndDisabled();
    ImGui::TextUnformatted("Rzut magnetometru:");
    for (int i = 0; i < 3; ++i) {
        if (i) ImGui::SameLine();
        if (ImGui::RadioButton(names[i], projection == i)) projection = i;
    }
    ImGui::TextWrapped("Kliknij wykres, aby wybrać pomiary do zapisu. Zielona ramka: zaznaczony, czerwona: odznaczony.");
    if (!state.message.empty()) ImGui::TextWrapped("%s", state.message.c_str());
    ImGui::Separator();
    int smoothingSamples = state.smoothingSamples;
    ImGui::SetNextItemWidth(180.0f * scale);
    if (ImGui::InputInt("Srednia ruchoma magnetometru: liczba probek", &smoothingSamples))
        connection.setSmoothingSamples(smoothingSamples);
    ImGui::TextWrapped("Zakres 1-1000, domyslnie 33. 1: bez wygladzania. Wspolne dla trzech IMU. Zmiana resetuje okno sredniej.");
    ImGui::TextUnformatted("Długość wektora magnetometru po kalibracji (nominalnie 1):");
    for (int i = 0; i < 3; ++i) {
        if (!state.calibrated[i]) {
            ImGui::TextDisabled("%s: kalibracja nie przeprowadzona", titles[i]);
        } else if (!state.magneticNormValid[i]) {
            ImGui::TextDisabled("%s: brak bieżącego pomiaru", titles[i]);
        } else {
            const double norm = state.magneticNorm[i];
            const bool warning = !std::isfinite(norm) || norm < 0.5 || norm > 1.5;
            ImGui::TextColored(warning ? ImVec4(1.0f, 0.25f, 0.25f, 1.0f)
                                      : ImGui::GetStyleColorVec4(ImGuiCol_Text),
                "%s: |m| = %.4f", titles[i], norm);
        }
    }
    ImGui::TextWrapped("Czerwony: poza umownym zakresem 0.5–1.5. Ostrzeżenie nie blokuje orientacji.");
    ImGui::EndChild();
    ImGui::SameLine(0, gap);
    ImGui::BeginChild("##calibration_plots", ImVec2(0, avail.y), false);
    const float width = std::max(1.0f, ImGui::GetContentRegionAvail().x);
    const float height = std::max(1.0f, (ImGui::GetContentRegionAvail().y - 3.0f * ImGui::GetTextLineHeightWithSpacing() - 3.0f * ImGui::GetStyle().ItemSpacing.y) / 3.0f);
    for (int i = 0; i < 3; ++i) {
        ImGui::PushID(i);
        ImGui::Text("%s / %s / %u", titles[i], names[projection], plots[i].count);
        const ImVec2 origin = ImGui::GetCursorScreenPos();
        const ImVec2 end(origin.x + width, origin.y + height);
        if (ImGui::InvisibleButton("##mag_plot", ImVec2(width, height)) && !state.recording) connection.selectPlot(i);
        auto* draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(origin, end, IM_COL32(18, 20, 23, 255));
        const ImVec2 center(origin.x + width * 0.5f, origin.y + height * 0.5f);
        for (int n = 1; n < 6; ++n) {
            const float x = origin.x + width * n / 6;
            const float y = origin.y + height * n / 6;
            draw->AddLine(ImVec2(x, origin.y), ImVec2(x, end.y), IM_COL32(55, 58, 64, 255));
            draw->AddLine(ImVec2(origin.x, y), ImVec2(end.x, y), IM_COL32(55, 58, 64, 255));
        }
        const auto& plot = plots[i];
        const int xAxis = projection, yAxis = (projection + 1) % 3;
        const double pixels = std::max(1.0f, std::min(width, height) * 0.5f - 3) / plot.radius[projection];
        draw->PushClipRect(origin, end, true);
        for (int pass = 0; pass < 2; ++pass) {
          for (unsigned n = 0; n < plot.count; ++n) {
            if (plot.recent[n] != (pass == 1)) continue;
            const float x = center.x + float((plot.points[n][xAxis] - plot.mean[xAxis]) * pixels);
            const float y = center.y - float((plot.points[n][yAxis] - plot.mean[yAxis]) * pixels);
            draw->AddRectFilled(ImVec2(x - 1, y - 1), ImVec2(x + 1, y + 1),
                pass == 1 ? IM_COL32(255, 55, 55, 255) : IM_COL32(100, 190, 250, 210));
          }
        }
        if (!plot.count) draw->AddText(center, IM_COL32(165, 165, 165, 255), "brak danych");
        draw->PopClipRect();
        draw->AddRect(origin, end, state.selected[i] ? IM_COL32(40, 205, 95, 255) : IM_COL32(220, 55, 55, 255));
        ImGui::PopID();
    }
    ImGui::EndChild();
}

static void configureStyle()
{
    ImGui::StyleColorsDark();

    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 0.0f;
    style.ChildRounding = 5.0f;
    style.FrameRounding = 4.0f;
    style.GrabRounding = 4.0f;
    style.TabRounding = 4.0f;
    style.ScrollbarRounding = 5.0f;
    style.WindowBorderSize = 0.0f;
    style.ChildBorderSize = 1.0f;
    style.ItemSpacing = ImVec2(10.0f, 8.0f);
    style.FramePadding = ImVec2(10.0f, 7.0f);
}

static void loadFont()
{
    ImGuiIO& io = ImGui::GetIO();

    static const ImWchar glyphRanges[] =
    {
        0x0020, 0x00FF,
        0x0100, 0x017F,
        0x0370, 0x03FF,
        0x2000, 0x206F,
        0x2190, 0x21FF,
        0
    };

    const char* fontPath = "assets/fonts/static/NotoSans-Regular.ttf";

    if (fs::exists(fontPath))
        io.Fonts->AddFontFromFileTTF(fontPath, 20.0f, nullptr, glyphRanges);
    else
    {
        std::cerr << "Brak fontu: " << fontPath << '\n';
        io.Fonts->AddFontDefault();
    }
}

static RobotState robotPose(const PoseState& p) {
    RobotState r;
    r.neck_bottom={p.neck_bottom_roll,p.neck_bottom_pitch,p.neck_bottom_yaw};
    r.neck_top={p.neck_top_roll,p.neck_top_pitch,p.neck_top_yaw};
    r.eye_left.yaw=p.eye_left_yaw;r.eye_right.yaw=p.eye_right_yaw;r.eye_pitch=p.eye_pitch;
    r.jaw.pitch=p.jaw_pitch;r.jaw.slide_left=p.jaw_slide_left;r.jaw.slide_right=p.jaw_slide_right;
    r.lip_left_up=p.lip_left_up;r.lip_left_down=p.lip_left_down;r.lip_right_up=p.lip_right_up;r.lip_right_down=p.lip_right_down;
    r.corner_left={p.corner_left_x,p.corner_left_y};r.corner_right={p.corner_right_x,p.corner_right_y};
    return r;
}
static void drawMotionBlock(ImVec2 start, ImVec2 size, const char* text) {
    auto* draw=ImGui::GetWindowDrawList();
    draw->AddRectFilled(start,ImVec2(start.x+size.x,start.y+size.y),IM_COL32(128,128,128,153));
    draw->AddText(ImVec2(start.x+20,start.y+20),IM_COL32(255,255,255,255),text);
}
static void drawSpiFrames(FtdiConnection& connection) {
    static bool open=false, frozen=false;
    static std::array<FtdiConnection::EspStatus,2> frames{};
    if(ImGui::Button("Podglad ramek SPI TX / RX")) open=true;
    if(!open) return;
    if(!frozen) frames=connection.snapshot().esp;
    ImGui::SetNextWindowSize(ImVec2(850,650),ImGuiCond_FirstUseEver);
    if(ImGui::Begin("Ramki ESP - surowe bajty HEX",&open)) {
        ImGui::Checkbox("Zamroz podglad (komunikacja dziala dalej)",&frozen);
        std::string report;
        for(int i=0;i<2;++i) {
            const auto& frame=frames[i].exchange;
            char line[160];
            std::snprintf(line,sizeof(line),"%s | wymiana %llu | FT_STATUS=%u | bajty=%u/88\n",
                i==0?"ESP_NECK":"ESP_EYE",static_cast<unsigned long long>(frame.number),
                unsigned(frame.status),unsigned(frame.transferred));
            report+=line;
            if(frame.number==0) {report+="Brak zarejestrowanej wymiany.\n\n";continue;}
            for(int direction=0;direction<2;++direction) {
                report+=direction==0?"TX (PC -> ESP):\n":"RX (ESP -> PC):\n";
                const auto& bytes=direction==0?frame.tx:frame.rx;
                for(int offset=0;offset<88;offset+=16) {
                    std::snprintf(line,sizeof(line),"%02X: ",offset);report+=line;
                    for(int n=offset;n<std::min(offset+16,88);++n) {
                        std::snprintf(line,sizeof(line),"%02X ",unsigned(bytes[n]));report+=line;
                    }
                    report+='\n';
                }
            }
            report+='\n';
        }
        if(ImGui::Button("Kopiuj TX i RX obu ESP")) ImGui::SetClipboardText(report.c_str());
        ImGui::TextWrapped("Ostatnia wymiana dla kazdego ESP. RX pochodzi z tej samej transmisji co TX, ale moze potwierdzac poprzednie polecenie. Przy bledzie FT lub niepelnej transmisji RX moze zawierac zera bufora.");
        ImGui::BeginChild("spi_hex",ImVec2(0,0),ImGuiChildFlags_Borders,ImGuiWindowFlags_HorizontalScrollbar);
        ImGui::TextUnformatted(report.c_str());
        ImGui::EndChild();
    }
    ImGui::End();
}

static void drawDebug(FtdiConnection& connection) {
    drawSpiFrames(connection);
    const auto state=connection.motionView();
    const bool blocked=state.procedure || state.moving;
    const ImVec2 start=ImGui::GetCursorScreenPos(), size=ImGui::GetContentRegionAvail();
    bool choice=false, jogHit=false;
    ImGui::BeginDisabled(blocked);
    const char* names[]={"Oko lewe poziom","Oko lewe pion","Oko prawe poziom","Oko prawe pion","Posuw prawy","Posuw lewy",
                         "Nieuzywany 6","Nieuzywany 7","Szyja 1","Szyja 2","Szyja 3","Szyja 4","Szyja 5","Szyja 6","Szczeka lewa","Szczeka prawa"};
    if(!state.connected) ImGui::TextDisabled("Offline — wyświetlane są ostatnie dane.");
    if(ImGui::BeginTable("debug_panels",2,ImGuiTableFlags_SizingStretchSame)) {
        for(int side=0;side<2;++side) {
            ImGui::TableNextColumn();ImGui::PushID(side);
            ImGui::TextUnformatted(side==0?"Szyja i szczęka lewa":"Oczy, posuwy i szczęka prawa");
            if(ImGui::BeginTable("axes",7,ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV)) {
                ImGui::TableSetupColumn("Odwróć",ImGuiTableColumnFlags_WidthFixed,50*uiScale());
                ImGui::TableSetupColumn("Oś / jednostka",ImGuiTableColumnFlags_WidthStretch,1.3f);
                ImGui::TableSetupColumn("Odczyt",ImGuiTableColumnFlags_WidthStretch,0.8f);
                ImGui::TableSetupColumn("Wysłane",ImGuiTableColumnFlags_WidthStretch,0.8f);
                ImGui::TableSetupColumn("Offset",ImGuiTableColumnFlags_WidthStretch,0.7f);
                ImGui::TableSetupColumn("Maks. / s",ImGuiTableColumnFlags_WidthStretch,0.6f);
                ImGui::TableSetupColumn("Jog PWM",ImGuiTableColumnFlags_WidthStretch,0.7f);
                ImGui::TableHeadersRow();
                const int axes[2][7]={{8,9,10,11,12,13,14},{1,3,0,2,4,5,15}};
                for(int a:axes[side]) {
                    ImGui::TableNextRow();ImGui::TableNextColumn();ImGui::PushID(a);
                    bool inverted=state.inverted[a];
                    ImGui::BeginDisabled(state.jogging);
                    ImGui::PushStyleColor(ImGuiCol_CheckMark,ImVec4(0.1f,1,0.3f,1));
                    if(ImGui::Checkbox("##invert",&inverted)) {connection.invertAxis(a);choice=true;}
                    choice |= ImGui::IsItemHovered();ImGui::PopStyleColor();ImGui::EndDisabled();
                    ImGui::TableNextColumn();
                    const std::string axisLabel=std::string(names[a])+(a>=14?" [deg]":" [mm]");
                    if(ImGui::Selectable(axisLabel.c_str(),(selectedDebugAxes>>a)&1,0,ImVec2(0,30*uiScale()))) {
                        selectedDebugAxes=ImGui::GetIO().KeyCtrl?uint16_t(selectedDebugAxes^(1u<<a)):uint16_t(1u<<a);choice=true;}
                    choice |= ImGui::IsItemHovered();
                    ImGui::TableNextColumn();ImGui::SetNextItemWidth(-1);
                    float value=float(state.position[a]);
                    ImGui::InputFloat("##position",&value,0,0,"%.3f",ImGuiInputTextFlags_ReadOnly);
                    ImGui::TableNextColumn();ImGui::SetNextItemWidth(-1);
                    float sent=state.sent[a];
                    ImGui::BeginDisabled(!state.connected || !state.sentValid[a]);
                    // JOG frame: the value is PWM, shown in yellow.
                    const bool sentJog=state.sentValid[a] && state.sentJog[a];
                    if(sentJog) ImGui::PushStyleColor(ImGuiCol_Text,ImVec4(1.0f,0.85f,0.1f,1.0f));
                    ImGui::InputFloat("##sent",&sent,0,0,"%.3f",ImGuiInputTextFlags_ReadOnly);
                    if(sentJog) ImGui::PopStyleColor();
                    ImGui::EndDisabled();
                    ImGui::TableNextColumn();ImGui::SetNextItemWidth(-1);
                    float offset=float(state.offset[a]);
                    ImGui::InputFloat("##offset",&offset,0,0,"%.1f",ImGuiInputTextFlags_ReadOnly);
                    ImGui::TableNextColumn();ImGui::SetNextItemWidth(-1);
                    double speed=state.maxSpeed[a];
                    ImGui::BeginDisabled(state.jogging);
                    if(ImGui::InputDouble("##max_speed",&speed,0,0,"%.2f",ImGuiInputTextFlags_EnterReturnsTrue)) connection.setMaxSpeed(a,speed);
                    choice |= ImGui::IsItemHovered() || ImGui::IsItemActive();
                    ImGui::EndDisabled();
                    ImGui::TableNextColumn();ImGui::SetNextItemWidth(-1);
                    int jogPwm=state.jogPwm[a];
                    ImGui::BeginDisabled(state.jogging);
                    if(ImGui::InputInt("##jog_pwm",&jogPwm,0,0,ImGuiInputTextFlags_EnterReturnsTrue)) connection.setJogPwm(a,jogPwm);
                    choice |= ImGui::IsItemHovered() || ImGui::IsItemActive();
                    ImGui::EndDisabled();ImGui::PopID();
                }
                ImGui::EndTable();
            }
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
    ImGui::TextWrapped("Szczęka: odczyt kąta absolutnego, komenda względem 90°. Wysłane pokazuje wartość ramki; żółta = jog (PWM). Maks. / s (> 0): zatwierdź Enter, zapis do config.csv. Jog PWM (0–4095): zatwierdź Enter, zapis do config.csv; każda wybrana oś jedzie z własną wartością.");
    ImGui::Spacing();
    ImGui::TextUnformatted("Jog");ImGui::SameLine();
    ImGui::BeginDisabled(!selectedDebugAxes || !state.connected);
    bool held[2]{};
    for(int n=0;n<2;++n) {
        if(n) ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_ButtonActive,ImVec4(0.1f,0.65f,0.2f,1));
        ImGui::Button(n==0?"##jog_up":"##jog_down",ImVec2(100*uiScale(),80*uiScale()));
        const ImVec2 lo=ImGui::GetItemRectMin(), hi=ImGui::GetItemRectMax();
        const ImVec2 center((lo.x+hi.x)*0.5f,(lo.y+hi.y)*0.5f);
        const float r=20*uiScale(), direction=n==0?-1.0f:1.0f;
        ImGui::GetWindowDrawList()->AddTriangle(
            ImVec2(center.x,center.y+direction*r),
            ImVec2(center.x-r,center.y-direction*r*0.7f),
            ImVec2(center.x+r,center.y-direction*r*0.7f),
            ImGui::GetColorU32(ImGuiCol_Text),2*uiScale());
        held[n]=ImGui::IsItemActive() && ImGui::IsMouseDown(ImGuiMouseButton_Left);
        jogHit |= ImGui::IsItemHovered();ImGui::PopStyleColor();
    }
    static int offsetStep=1;
    static const double offsetSteps[3]={0.1,1.0,10.0};
    static const char* const offsetStepLabels[3]={"0,1 mm","1 mm","10 mm"};
    ImGui::SameLine(0,30*uiScale());ImGui::TextUnformatted("Offset");ImGui::SameLine();
    ImGui::BeginDisabled(state.jogging);
    for(int n=0;n<2;++n) {
        if(n) ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_ButtonActive,ImVec4(0.1f,0.65f,0.2f,1));
        const bool clicked=ImGui::Button(n==0?"##offset_up":"##offset_down",ImVec2(100*uiScale(),80*uiScale()));
        const ImVec2 lo=ImGui::GetItemRectMin(), hi=ImGui::GetItemRectMax();
        const ImVec2 center((lo.x+hi.x)*0.5f,(lo.y+hi.y)*0.5f);
        const float r=20*uiScale(), direction=n==0?-1.0f:1.0f;
        ImGui::GetWindowDrawList()->AddTriangle(
            ImVec2(center.x,center.y+direction*r),
            ImVec2(center.x-r,center.y-direction*r*0.7f),
            ImVec2(center.x+r,center.y-direction*r*0.7f),
            ImGui::GetColorU32(ImGuiCol_Text),2*uiScale());
        if(clicked) for(int a=0;a<16;++a) if((selectedDebugAxes>>a)&1) connection.adjustOffset(a,n==0?offsetSteps[offsetStep]:-offsetSteps[offsetStep]);
        jogHit |= ImGui::IsItemHovered();ImGui::PopStyleColor();
    }
    ImGui::EndDisabled();
    ImGui::EndDisabled();
    // Step selection stays usable without a selected axis, offline and during jog.
    ImGui::SameLine();
    ImGui::BeginGroup();
    for(int s=0;s<3;++s) {
        ImGui::RadioButton(offsetStepLabels[s],&offsetStep,s);
        jogHit |= ImGui::IsItemHovered();
    }
    ImGui::EndGroup();
    if(ImGui::IsMouseClicked(0) && !choice && !jogHit) selectedDebugAxes=0;
    connection.requestJog(selectedDebugAxes,!blocked && held[0],!blocked && held[1]);
    ImGui::TextWrapped("%s",state.message.c_str());
    ImGui::EndDisabled();
    if(blocked) drawMotionBlock(start,size,state.procedure?"Block - wykonywanie kalibracji":"Block - wykonywanie ruchu");
    const char* diagnosticsLabel = "zbieraj dane diagnostyczne";
    const float diagnosticWidth = ImGui::CalcTextSize(diagnosticsLabel).x + ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x;
    ImGui::SetCursorScreenPos(ImVec2(start.x + std::max(0.0f, size.x-diagnosticWidth-8*uiScale()),
        std::max(ImGui::GetCursorScreenPos().y, start.y+size.y-ImGui::GetFrameHeight()-8*uiScale())));
    bool diagnostics = connection.diagnosticsEnabled();
    if (ImGui::Checkbox(diagnosticsLabel, &diagnostics)) connection.setDiagnosticsEnabled(diagnostics);

}

static void drawRootGui(
    PoseState& pose,
    MeasuredOrientation& measured,
    PresetStore& presetStore,
    std::string& presetStatus,
    const GLTexture& cam1,
    const GLTexture& cam2,
    const GLTexture& faceTexture,
    const GLTexture& jawTexture,
    const GLTexture& headTexture,
    CameraWorker& camera1,
    CameraWorker& camera2,
    FtdiConnection& connection)
{
    ImGuiViewport* viewport = ImGui::GetMainViewport();

    ImGui::SetNextWindowPos(viewport->WorkPos, ImGuiCond_Always);
    ImGui::SetNextWindowSize(viewport->WorkSize, ImGuiCond_Always);

    const ImGuiWindowFlags flags =
        ImGuiWindowFlags_NoDecoration |
        ImGuiWindowFlags_NoMove |
        ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoSavedSettings |
        ImGuiWindowFlags_NoBringToFrontOnFocus |
        ImGuiWindowFlags_NoNavFocus |
        ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;

    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12.0f, 10.0f));
    ImGui::Begin("##RobotFTDI_Root", nullptr, flags);



    const auto motion=connection.motionView();
    static int previousTab=-1;
    int currentTab=-1;
    auto enter=[&](int tab) {currentTab=tab;if(previousTab!=tab) {selectedDebugAxes=0;selectedPreset=-1;connection.requestJog(0,false,false);} };
    auto guarded=[&](auto draw) {
        const ImVec2 start=ImGui::GetCursorScreenPos(), size=ImGui::GetContentRegionAvail();
        ImGui::BeginDisabled(motion.procedure || motion.jogging);draw();ImGui::EndDisabled();
        if(motion.procedure || motion.jogging) drawMotionBlock(start,size,motion.procedure?"Block - wykonywanie kalibracji":"Block - wykonywanie jog");
    };
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(28.0f * uiScale(), 14.0f * uiScale()));
    if (ImGui::BeginTabBar("##MainTabs", ImGuiTabBarFlags_FittingPolicyResizeDown))
    {
        const auto status = connection.snapshot();
        const bool disconnected = status.state == FtdiConnection::State::Disconnected;
        const bool online = status.state == FtdiConnection::State::Online;
        const ImVec4 color = disconnected ? ImVec4(0.28f, 0.30f, 0.33f, 1.0f)
            : online ? ImVec4(0.08f, 0.48f, 0.23f, 1.0f) : ImVec4(0.65f, 0.13f, 0.16f, 1.0f);
        ImGui::PushStyleColor(ImGuiCol_Tab, color);
        ImGui::PushStyleColor(ImGuiCol_TabHovered, ImVec4(color.x + 0.08f, color.y + 0.08f, color.z + 0.08f, 1.0f));
        const char* label = disconnected ? "FTDI: disconnected###ftdi_status"
            : online ? "FTDI: Online###ftdi_status" : "FTDI: Offline###ftdi_status";
        if (ImGui::TabItemButton(label, ImGuiTabItemFlags_Trailing | ImGuiTabItemFlags_NoTooltip))
            connection.toggle(status.revision);
        if (ImGui::IsItemHovered()) {
            // Reason reported by the FTDI layer (open / connection check), if any.
            ImGui::BeginTooltip();
            ImGui::PushTextWrapPos(ImGui::GetFontSize() * 32.0f);
            ImGui::TextUnformatted(disconnected ? u8"FT232H nie jest otwarty."
                : online ? u8"FT232H otwarty, komunikacja włączona. Kliknij: Offline."
                : u8"FT232H otwarty, komunikacja wyłączona. Kliknij: Online.");
            if (!status.error.empty()) ImGui::TextWrapped(u8"Powód: %s", status.error.c_str());
            // Online, but neither ESP answers and no IMU data changes (an unpowered bus reads zeros).
            if (online && !status.esp[0].responding && !status.esp[1].responding) {
                bool imuAlive = false;
                for (const auto& imu : connection.imuInfo())
                    imuAlive = imuAlive || imu.accelChanging || imu.gyroChanging || imu.magChanging;
                if (!imuAlive) ImGui::TextUnformatted(u8"Brak odpowiedzi, możliwy brak zasilania.");
            }
            ImGui::PopTextWrapPos();
            ImGui::EndTooltip();
        }
        ImGui::PopStyleColor(2);

        const char* espLabels[] = {"ESP_NECK", "ESP_EYE"};
        const char* espErrors[] = {
            u8"Zatrzymany na żądanie PC (wyłączenie przekaźnika)",
            u8"Brak synchronizacji, błędny indeks lub timeout",
            "NaN / Inf w poleceniu",
            u8"Polecenie poza zakresem lub nadmierny skok",
            u8"Nieprawidłowy odczyt pozycji",
            u8"Błąd PCA: nie potwierdzono wyłączenia przekaźnika (drugie ESP też wyłącza)",
            u8"Anomalia PCA usunięta (przekaźnik przy starcie / latch up), przekaźnik wyłączony"
        };
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(12.0f * uiScale(), 14.0f * uiScale()));
        for (int i = 0; i < 2; ++i) {
            const auto& esp = status.esp[i];
            const bool available = online && esp.responding;
            const bool fault = esp.errors || !esp.localError.empty();
            // Yellow: working, but frames were rejected recently (transient, cleared after 1 s).
            const bool warning = esp.warnings || esp.replyRejected;
            const ImVec4 espColor = !available ? ImVec4(0.28f, 0.30f, 0.33f, 1)
                : fault || !esp.synchronized ? ImVec4(0.65f, 0.13f, 0.16f, 1)
                : warning ? ImVec4(0.72f, 0.56f, 0.06f, 1) : ImVec4(0.08f, 0.48f, 0.23f, 1);
            ImGui::PushStyleColor(ImGuiCol_Tab, espColor);
            ImGui::PushStyleColor(ImGuiCol_TabHovered, espColor);
            if(ImGui::TabItemButton(espLabels[i], ImGuiTabItemFlags_Trailing | ImGuiTabItemFlags_NoTooltip))
                connection.requestEspReset(i);
            if (ImGui::IsItemHovered()) {
                ImGui::BeginTooltip();
                ImGui::PushTextWrapPos(ImGui::GetFontSize() * 32.0f);
                ImGui::TextUnformatted(!online ? "Brak komunikacji: FTDI Offline / disconnected."
                    : !available ? u8"Brak poprawnej odpowiedzi protokołu ESP."
                    : fault ? u8"Błędy ESP / PC:" : !esp.synchronized ? u8"Oczekiwanie na synchronizację ESP."
                    : warning ? u8"Działa, ostrzeżenia (odrzucone ramki w ostatniej sekundzie):"
                    : u8"Komunikacja poprawna, brak błędów.");
                // Errors reported by the ESP stay listed after it stopped responding.
                if (online && esp.errors && !available) ImGui::TextUnformatted(u8"Błędy zgłoszone przez ESP przed utratą odpowiedzi:");
                if (online) for (int bit = 0; bit < 7; ++bit)
                    if (esp.errors & (1u << bit)) ImGui::BulletText("%s", espErrors[bit]);
                if (available && (esp.warnings & 0x01)) ImGui::BulletText(u8"ESP odrzuciło ramkę PC: złe CRC");
                if (available && (esp.warnings & 0x02)) ImGui::BulletText(u8"ESP odrzuciło ramkę PC: zła para żądań");
                if (available && esp.replyRejected) ImGui::BulletText(u8"PC odrzuciło odpowiedź ESP: złe CRC / para statusu");
                if(!esp.localError.empty()) ImGui::TextWrapped("PC: %s",esp.localError.c_str());
                if(online && esp.resetReasonKnown) {
                    // esp_reset_reason_t (ESP-IDF 3.3)
                    auto reasonText=[](unsigned r) -> const char* {
                        static const char* texts[]={u8"nieznany",u8"włączenie zasilania",u8"pin EN (reset zewnętrzny)",
                            u8"reset programowy",u8"wyjątek (panic)",u8"watchdog przerwań",u8"watchdog zadań",
                            u8"inny watchdog",u8"wybudzenie z deep sleep",u8"brownout (spadek napięcia)",u8"SDIO"};
                        return r<sizeof(texts)/sizeof(texts[0])?texts[r]:u8"nieznany kod";
                    };
                    ImGui::Text(u8"Start ESP: %s",esp.resetReason==3?u8"RESET z PC / reset programowy":reasonText(esp.resetReason));
                    ImGui::Text(u8"Ostatni restart nie z PC: %s (%u)",reasonText(esp.unexpectedResetReason),unsigned(esp.unexpectedResetReason));
                }
                if(online) {
                    if(esp.lastValidReply==std::chrono::steady_clock::time_point{})
                        ImGui::TextUnformatted(u8"Ostatnia poprawna odpowiedź: brak od resetu");
                    else ImGui::Text(u8"Ostatnia poprawna odpowiedź: %.1f s temu",
                        std::chrono::duration<double>(std::chrono::steady_clock::now()-esp.lastValidReply).count());
                }
                if(online && esp.replySeen) {
                    const auto& b=esp.rawStatus;
                    ImGui::Text("RX status HEX: %02X %02X %02X %02X %02X %02X %02X %02X",
                        unsigned(b[0]),unsigned(b[1]),unsigned(b[2]),unsigned(b[3]),
                        unsigned(b[4]),unsigned(b[5]),unsigned(b[6]),unsigned(b[7]));
                }
                if(esp.indexLogCount) {
                    std::string log="Indeks po synchronizacji (PC/ESP):";
                    for(int n=0;n<esp.indexLogCount;++n) {
                        char pair[12];
                        std::snprintf(pair,sizeof(pair)," %02X/%02X",unsigned(esp.indexLog[n][0]),unsigned(esp.indexLog[n][1]));
                        log+=pair;
                    }
                    ImGui::TextWrapped("%s",log.c_str());
                }
                ImGui::TextUnformatted(online ? u8"Kliknij, aby zażądać resetu ESP. Wymaga zgodnego firmware."
                    : u8"Reset wymaga FTDI Online.");
                ImGui::PopTextWrapPos();
                ImGui::EndTooltip();
            }
            ImGui::PopStyleColor(2);
        }
        ImGui::PopStyleVar();

        const auto calibrationStatus = connection.calibration();
        const auto imuInfo = connection.imuInfo();
        const char* imuLabels[] = {"IMU base", "IMU neck", "IMU head"};
        for (int i = 0; i < 3; ++i) {
            const int value = calibrationStatus.imu[i];
            const ImVec4 imuColor = value == 0 ? ImVec4(0.28f, 0.30f, 0.33f, 1)
                : value == 2 ? ImVec4(0.08f, 0.48f, 0.23f, 1) : ImVec4(0.65f, 0.13f, 0.16f, 1);
            ImGui::PushStyleColor(ImGuiCol_Tab, imuColor);
            ImGui::PushStyleColor(ImGuiCol_TabHovered, imuColor);
            ImGui::TabItemButton(imuLabels[i], ImGuiTabItemFlags_Trailing | ImGuiTabItemFlags_NoTooltip);
            ImGui::PopStyleColor(2);
            if (ImGui::IsItemHovered()) {
                const auto& info = imuInfo[i];
                ImGui::BeginTooltip();
                ImGui::PushTextWrapPos(ImGui::GetFontSize() * 32.0f);
                ImGui::TextUnformatted(!online ? "FTDI Offline / disconnected."
                    : value == 2 ? u8"Magnetometr zmienia dane."
                    : value == 1 ? u8"Magnetometr nie zmienia danych albo błąd odczytu."
                    : u8"Nieskonfigurowane.");
                if (online) {
                    ImGui::TextUnformatted(info.configured
                        ? u8"Konfiguracja wysłana (bez odczytu zwrotnego - nie potwierdza obecności IMU)."
                        : u8"Konfiguracja nie wysłana.");
                    ImGui::Text(u8"Odczyty od Online: %d, ostatni odczyt SPI: %s", info.samples, info.read ? "OK" : u8"błąd");
                    if (info.whoAmICount) ImGui::Text(u8"WHO_AM_I: 0x%02X (oczekiwane 0x69 / 0x6A), odczytów: %d",
                        unsigned(info.whoAmI), info.whoAmICount);
                    auto vector = [](const char* name, const std::array<std::int32_t, 3>& v, bool changing) {
                        ImGui::Text(u8"%s: %6d %6d %6d  %s", name, int(v[0]), int(v[1]), int(v[2]),
                            changing ? u8"(zmienia się)" : u8"(bez zmian)");
                    };
                    vector("Akcelerometr", info.accel, info.accelChanging);
                    vector(u8"Żyroskop    ", info.gyro, info.gyroChanging);
                    vector("Magnetometr ", info.mag, info.magChanging);
                    ImGui::Text(u8"Magnetometr bez zmian od: %.0f ms", info.magUnchangedMs);
                    if (info.reinitCount == 0) ImGui::TextUnformatted(u8"Rekonfiguracje po utracie zasilania: 0");
                    else ImGui::Text(u8"Rekonfiguracje po utracie zasilania: %d, ostatnia %.1f s temu", info.reinitCount,
                        std::chrono::duration<double>(std::chrono::steady_clock::now() - info.lastReinit).count());
                    if (!info.error.empty()) ImGui::TextWrapped(u8"Błąd: %s", info.error.c_str());
                }
                ImGui::PopTextWrapPos();
                ImGui::EndTooltip();
            }
        }

        if (ImGui::BeginTabItem("Oczy"))
        {
            enter(0);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * uiScale(), 7.0f * uiScale()));
            ImGui::BeginChild("content_Oczy", ImVec2(0, 0), false);
            guarded([&] { drawEyesTab(pose, cam1, cam2, camera1, camera2); });
            ImGui::EndChild();
            ImGui::PopStyleVar();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("Twarz"))
        {
            enter(1);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * uiScale(), 7.0f * uiScale()));
            ImGui::BeginChild("content_Twarz", ImVec2(0, 0), false);
            guarded([&] { drawFaceTab(pose, faceTexture, jawTexture); });
            ImGui::EndChild();
            ImGui::PopStyleVar();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("Szyja"))
        {
            enter(2);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * uiScale(), 7.0f * uiScale()));
            ImGui::BeginChild("content_Szyja", ImVec2(0, 0), false);
            guarded([&] { drawNeckTab(pose, measured, headTexture, connection); });
            ImGui::EndChild();
            ImGui::PopStyleVar();
            ImGui::EndTabItem();
        }

        if (ImGui::BeginTabItem("Zapis"))
        {
            enter(3);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * uiScale(), 7.0f * uiScale()));
            ImGui::BeginChild("content_Zapis", ImVec2(0, 0), false);
            guarded([&] { drawPresetsTab(pose, presetStore, presetStatus); });
            ImGui::EndChild();
            ImGui::PopStyleVar();
            ImGui::EndTabItem();
        }

        if(ImGui::BeginTabItem("Homing")) {
            enter(6);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding,ImVec2(10.0f*uiScale(),7.0f*uiScale()));
            ImGui::BeginChild("content_Homing",ImVec2(0,0),false);
            drawHomingTab(connection);
            ImGui::EndChild();
            ImGui::PopStyleVar();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("Kalibracja"))
        {
            enter(4);
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(10.0f * uiScale(), 7.0f * uiScale()));
            ImGui::BeginChild("content_Kalibracja", ImVec2(0, 0), false);
            drawCalibrationTab(connection);
            ImGui::EndChild();
            ImGui::PopStyleVar();
            ImGui::EndTabItem();
        }

        if(ImGui::BeginTabItem("Debug")) {enter(5);drawDebug(connection);ImGui::EndTabItem();}
        previousTab=currentTab;
        ImGui::EndTabBar();
    }

    ImGui::PopStyleVar();
    ImGui::End();
    ImGui::PopStyleVar();
}

static int runGui()
{
    if (!glfwInit())
    {
        std::cerr << "GLFW init failed.\n";
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_MAXIMIZED, GLFW_TRUE);

    GLFWwindow* window = glfwCreateWindow(1920, 1080, "Robot FTDI", nullptr, nullptr);

    if (!window)
    {
        std::cerr << "GLFW window creation failed.\n";
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();

    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

    configureStyle();
    loadFont();

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    GLTexture faceTexture;
    GLTexture jawTexture;
    GLTexture headTexture;
    GLTexture cameraTexture1;
    GLTexture cameraTexture2;

    loadImageTexture("assets/images/twarz.PNG", faceTexture);
    loadImageTexture("assets/images/jaw_sideways.PNG", jawTexture);
    loadImageTexture("assets/images/glowa_iso.png", headTexture);

    CameraWorker camera1(0);
    CameraWorker camera2(1);
    static FtdiConnection connection;
    connection.start();
    loadCameraConfig(camera1, camera2);
    camera1.start();
    camera2.start();
    CameraReconnector cameraReconnector(camera1, camera2);

    PoseState pose;
    MeasuredOrientation measured;

    PresetStore presetStore("presets/robot_presets.json");
    std::string presetStatus;
    presetStore.ensureAndLoad(presetStatus);

    cv::Mat frame1;
    cv::Mat frame2;

    // F11: full screen on the monitor that holds most of the window / back to the previous window.
    int windowedX = 0, windowedY = 0, windowedW = 1920, windowedH = 1080;
    auto toggleFullscreen = [&] {
        if (glfwGetWindowMonitor(window)) {
            glfwSetWindowMonitor(window, nullptr, windowedX, windowedY, windowedW, windowedH, 0);
            return;
        }
        glfwGetWindowPos(window, &windowedX, &windowedY);
        glfwGetWindowSize(window, &windowedW, &windowedH);
        int count = 0;
        GLFWmonitor** monitors = glfwGetMonitors(&count);
        GLFWmonitor* best = glfwGetPrimaryMonitor();
        long bestArea = -1;
        for (int i = 0; i < count; ++i) {
            int mx = 0, my = 0;
            glfwGetMonitorPos(monitors[i], &mx, &my);
            const GLFWvidmode* mode = glfwGetVideoMode(monitors[i]);
            if (!mode) continue;
            const long w = std::max(0, std::min(windowedX + windowedW, mx + mode->width) - std::max(windowedX, mx));
            const long h = std::max(0, std::min(windowedY + windowedH, my + mode->height) - std::max(windowedY, my));
            if (w * h > bestArea) { bestArea = w * h; best = monitors[i]; }
        }
        if (const GLFWvidmode* mode = best ? glfwGetVideoMode(best) : nullptr)
            glfwSetWindowMonitor(window, best, 0, 0, mode->width, mode->height, mode->refreshRate);
    };

    while (!glfwWindowShouldClose(window))
    {
        glfwPollEvents();

        if (camera1.getLatest(frame1))
        {
            cv::rotate(frame1, frame1, camera1.rotated180() ? cv::ROTATE_90_CLOCKWISE : cv::ROTATE_90_COUNTERCLOCKWISE);
            uploadCvMat(cameraTexture1, frame1);
        }
        else if (!camera1.focusState().connected) cameraTexture1.destroy(); // unplugged: "Brak sygnału"

        if (camera2.getLatest(frame2))
        {
            cv::rotate(frame2, frame2, camera2.rotated180() ? cv::ROTATE_90_COUNTERCLOCKWISE : cv::ROTATE_90_CLOCKWISE);
            uploadCvMat(cameraTexture2, frame2);
        }
        else if (!camera2.focusState().connected) cameraTexture2.destroy();

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        ImGui::GetIO().FontGlobalScale = uiScale();

        // Consume only newly zeroed axes before detecting user edits. This must
        // not enqueue a whole-pose IK move merely because homing reset a slider.
        static std::array<std::uint64_t,16> seenZero{};
        const auto zeroState=connection.motionView();
        for(int a=0;a<16;++a) if(seenZero[a]!=zeroState.zeroRevision[a]) {
            seenZero[a]=zeroState.zeroRevision[a];
            if(a==0) pose.eye_left_yaw=0;
            if(a==1) pose.eye_right_yaw=0;
            if(a==2 || a==3) pose.eye_pitch=0;
            if(a==4) pose.jaw_slide_left=0;
            if(a==5) pose.jaw_slide_right=0;
            if(a>=8 && a<14) {
                pose.neck_bottom_roll=pose.neck_bottom_pitch=pose.neck_bottom_yaw=0;
                pose.neck_top_roll=pose.neck_top_pitch=pose.neck_top_yaw=0;
            }
        }
        const PoseState before=pose;
        drawRootGui(
            pose, measured, presetStore, presetStatus,
            cameraTexture1, cameraTexture2,
            faceTexture, jawTexture, headTexture, camera1, camera2, connection);

        constrainPose(pose);
        if(std::memcmp(&before,&pose,sizeof(PoseState))!=0) connection.requestPose(robotPose(pose));
        ImGui::Render();

        int framebufferWidth = 0;
        int framebufferHeight = 0;
        glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);

        glViewport(0, 0, framebufferWidth, framebufferHeight);
        glClearColor(0.055f, 0.060f, 0.070f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);

        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
        // Switched between frames, so the next frame is laid out for the new size.
        if (ImGui::IsKeyPressed(ImGuiKey_F11, false)) toggleFullscreen();
    }

    connection.stop();
    camera1.stop();
    camera2.stop();

    cameraTexture1.destroy();
    cameraTexture2.destroy();
    faceTexture.destroy();
    jawTexture.destroy();
    headTexture.destroy();

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();

    return 0;
}

int main()
{
    SingleInstance instance;
    if (instance.status() != SingleInstance::Status::Acquired) {
        const bool running = instance.status() == SingleInstance::Status::AlreadyRunning;
        const std::string message = running ? "Robot FTDI jest juz uruchomiony."
            : "Nie mozna zablokowac drugiej instancji: " + instance.error();
#ifdef _WIN32
        MessageBoxA(nullptr, message.c_str(), "Robot FTDI", MB_OK | (running ? MB_ICONINFORMATION : MB_ICONERROR));
#else
        std::cerr << message << '\n';
#endif
        return running ? 0 : 1;
    }
#ifdef _WIN32
    // 1 ms system timer (default ~15.6 ms): even SPI frame spacing from the worker's waits.
    timeBeginPeriod(1);
#endif
    // GUI runs in its own thread. Hardware/planner workers can be added later.
    int guiResult = 0;

    std::thread guiThread(
        [&guiResult]()
        {
            guiResult = runGui();
        });

    guiThread.join();
#ifdef _WIN32
    timeEndPeriod(1);
#endif
    return guiResult;
}

// // test zależności systemowych, czy działa w ogóle kompilacja i linkowanie z bibliotekami

// #include <iostream>
// #include <vector>
// #include <cmath>

// #include <opencv2/opencv.hpp>

// #include <GLFW/glfw3.h>


// #ifndef GL_CLAMP_TO_EDGE
// #define GL_CLAMP_TO_EDGE 0x812F
// #endif

// #include "imgui.h"
// #include "backends/imgui_impl_glfw.h"
// #include "backends/imgui_impl_opengl3.h"


// // ============================================================
// // OpenCV frame -> OpenGL texture
// // ============================================================

// static GLuint createTexture()
// {
//     GLuint texture = 0;

//     glGenTextures(1, &texture);
//     glBindTexture(GL_TEXTURE_2D, texture);

//     glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
//     glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

//     glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
//     glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

//     glBindTexture(GL_TEXTURE_2D, 0);

//     return texture;
// }


// static void updateTexture(GLuint texture, const cv::Mat& frame)
// {
//     if (frame.empty())
//         return;

//     cv::Mat rgba;

//     cv::cvtColor(frame, rgba, cv::COLOR_BGR2RGBA);

//     glBindTexture(GL_TEXTURE_2D, texture);

//     glPixelStorei(GL_UNPACK_ALIGNMENT, 1);

//     glTexImage2D(
//         GL_TEXTURE_2D,
//         0,
//         GL_RGBA,
//         rgba.cols,
//         rgba.rows,
//         0,
//         GL_RGBA,
//         GL_UNSIGNED_BYTE,
//         rgba.data
//     );

//     glBindTexture(GL_TEXTURE_2D, 0);
// }


// // ============================================================
// // Main
// // ============================================================

// int main()
// {
//     // --------------------------------------------------------
//     // GLFW
//     // --------------------------------------------------------

//     if (!glfwInit())
//     {
//         std::cerr << "GLFW init failed\n";
//         return 1;
//     }

//     glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
//     glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);

//     GLFWwindow* window = glfwCreateWindow(
//         1280,
//         720,
//         "Robot FTDI - GUI test",
//         nullptr,
//         nullptr
//     );

//     if (!window)
//     {
//         std::cerr << "GLFW window creation failed\n";
//         glfwTerminate();
//         return 1;
//     }

//     glfwMakeContextCurrent(window);

//     // VSync
//     glfwSwapInterval(1);


//     // --------------------------------------------------------
//     // Dear ImGui
//     // --------------------------------------------------------

//     IMGUI_CHECKVERSION();
//     ImGui::CreateContext();

//     ImGuiIO& io = ImGui::GetIO();

//     io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

//     // --------------------------------------------------------
//     // Noto Sans
//     // --------------------------------------------------------

//     ImFont* font = io.Fonts->AddFontFromFileTTF(
//         "assets/fonts/static/NotoSans-Regular.ttf",
//         20.0f
//     );

//     if (!font)
//         std::cerr << "Warning: could not load NotoSans-Regular.ttf\n";


//     ImGui::StyleColorsDark();

//     ImGui_ImplGlfw_InitForOpenGL(window, true);
//     ImGui_ImplOpenGL3_Init("#version 330");


//     // --------------------------------------------------------
//     // OpenCV camera
//     // --------------------------------------------------------

//     cv::VideoCapture camera(0);

//     if (!camera.isOpened())
//     {
//         std::cerr << "Warning: camera 0 could not be opened\n";
//     }
//     else
//     {
//         camera.set(cv::CAP_PROP_FRAME_WIDTH, 640);
//         camera.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
//     }

//     GLuint cameraTexture = createTexture();

//     cv::Mat frame;


//     // --------------------------------------------------------
//     // Sinusoid
//     // --------------------------------------------------------

//     constexpr int SAMPLE_COUNT = 500;

//     std::vector<float> sine(SAMPLE_COUNT);

//     for (int i = 0; i < SAMPLE_COUNT; ++i)
//     {
//         const float x =
//             static_cast<float>(i) /
//             static_cast<float>(SAMPLE_COUNT - 1) *
//             4.0f * 3.14159265358979323846f;

//         sine[i] = std::sin(x);
//     }


//     // ========================================================
//     // Main loop
//     // ========================================================

//     while (!glfwWindowShouldClose(window))
//     {
//         glfwPollEvents();


//         // ----------------------------------------------------
//         // Camera
//         // ----------------------------------------------------

//         if (camera.isOpened())
//         {
//             camera >> frame;

//             if (!frame.empty())
//                 updateTexture(cameraTexture, frame);
//         }


//         // ----------------------------------------------------
//         // Begin ImGui frame
//         // ----------------------------------------------------

//         ImGui_ImplOpenGL3_NewFrame();
//         ImGui_ImplGlfw_NewFrame();
//         ImGui::NewFrame();


//         // ====================================================
//         // GUI
//         // ====================================================

//         ImGui::Begin("Robot FTDI - test GUI");


//         // ----------------------------------------------------
//         // Camera
//         // ----------------------------------------------------

//         ImGui::Text("Kamera");

//         if (!frame.empty())
//         {
//             const float width  = 640.0f;
//             const float height = 480.0f;

//             ImGui::Image(
//                 (ImTextureID)(intptr_t)cameraTexture,
//                 ImVec2(width, height)
//             );
//         }
//         else
//         {
//             ImGui::TextDisabled("Brak obrazu z kamery.");
//         }


//         ImGui::Separator();


//         // ----------------------------------------------------
//         // Sinusoid
//         // ----------------------------------------------------

//         ImGui::Text("Wykres sinusoidy");

//         ImGui::PlotLines(
//             "sin(x)",
//             sine.data(),
//             static_cast<int>(sine.size()),
//             0,
//             nullptr,
//             -1.1f,
//             1.1f,
//             ImVec2(600.0f, 180.0f)
//         );


//         // ----------------------------------------------------
//         // Basic diagnostics
//         // ----------------------------------------------------

//         ImGui::Separator();

//         ImGui::Text(
//             "FPS: %.1f",
//             io.Framerate
//         );

//         if (camera.isOpened())
//         {
//             ImGui::Text(
//                 "Kamera: %d x %d",
//                 frame.cols,
//                 frame.rows
//             );
//         }

//         ImGui::End();


//         // ====================================================
//         // Rendering
//         // ====================================================

//         ImGui::Render();

//         int displayWidth = 0;
//         int displayHeight = 0;

//         glfwGetFramebufferSize(
//             window,
//             &displayWidth,
//             &displayHeight
//         );

//         glViewport(
//             0,
//             0,
//             displayWidth,
//             displayHeight
//         );

//         glClearColor(
//             0.1f,
//             0.1f,
//             0.1f,
//             1.0f
//         );

//         glClear(GL_COLOR_BUFFER_BIT);

//         ImGui_ImplOpenGL3_RenderDrawData(
//             ImGui::GetDrawData()
//         );

//         glfwSwapBuffers(window);
//     }


//     // ========================================================
//     // Cleanup
//     // ========================================================

//     if (camera.isOpened())
//         camera.release();

//     glDeleteTextures(
//         1,
//         &cameraTexture
//     );

//     ImGui_ImplOpenGL3_Shutdown();
//     ImGui_ImplGlfw_Shutdown();

//     ImGui::DestroyContext();

//     glfwDestroyWindow(window);
//     glfwTerminate();

//     return 0;
// }

//#define MAGNETOMETER_ENABLE

// ****************************************************************************
// kalibracja magnetometru (IMU)
// estymacja macierzy błędu soft iron i hard iron w programie motion sensor calibration tool ze strony https://www.pjrc.com/store/prop_shield.html
// ****************************************************************************
// #include <iostream>
// #include <fstream>
// #include <chrono>
// #include <thread>
// #include <windows.h>

// #include "ftdi_spi.hpp"
// #include "shared_state.hpp"

// static void init_sensor_hub(FtdiSpi& spi, ImuModule& imu)
// {
//     uint8_t val = 0;
//     uint8_t rb  = 0;

//     // shut everything down first
//     val = 0x00;
//     spi.imuWrite(imu, 0x10, &val, 1);  // CTRL1_XL off
//     spi.imuWrite(imu, 0x11, &val, 1);  // CTRL2_G off
//     spi.imuWrite(imu, 0x19, &val, 1);  // CTRL10_C off
//     spi.imuWrite(imu, 0x1A, &val, 1);  // MASTER_CONFIG off
//     std::this_thread::sleep_for(std::chrono::milliseconds(20));

//     // enter Bank A
// val = 0x80;
// spi.imuWrite(imu, 0x01, &val, 1);

// // configure slave 0 WRITE to LIS3MDL CTRL_REG3 = 0x00 (continuous mode)
// val = 0x38;  // 0x1C << 1 = write mode
// spi.imuWrite(imu, 0x02, &val, 1);
// val = 0x22;  // CTRL_REG3
// spi.imuWrite(imu, 0x03, &val, 1);
// val = 0x01;  // write 1 byte
// spi.imuWrite(imu, 0x04, &val, 1);
// val = 0x00;  // continuous measurement mode
// spi.imuWrite(imu, 0x07, &val, 1);  // DATAWRITE_SLV0

// // return to normal bank
// val = 0x00;
// spi.imuWrite(imu, 0x01, &val, 1);

// // trigger the write
// val = 0x04; spi.imuWrite(imu, 0x19, &val, 1);
// val = 0x09; spi.imuWrite(imu, 0x1A, &val, 1);
// val = 0x40; spi.imuWrite(imu, 0x10, &val, 1);
// std::this_thread::sleep_for(std::chrono::milliseconds(50));

// // now disable and reconfigure for read...




//     // enter Bank A
//     val = 0x80;
//     spi.imuWrite(imu, 0x01, &val, 1);

//     // configure slave 0 to read 6 bytes from LIS3MDL OUT_X_L (0x28)
//     // address 0x1C read mode = 0x39
//     val = 0x39;
//     spi.imuWrite(imu, 0x02, &val, 1);  // SLV0_ADD read mode

//     // OUT_X_L with auto-increment bit set = 0xA8
//     val = 0xA8;
//     spi.imuWrite(imu, 0x03, &val, 1);  // SLV0_SUBADD

//     // read 6 bytes
//     val = 0x06;
//     spi.imuWrite(imu, 0x04, &val, 1);  // SLV0_CONFIG

//     // readback
//     spi.imuRead(imu, 0x02, &rb, 1);
//     std::cout << "SLV0_ADD    = 0x" << std::hex << (int)rb << std::dec << '\n';
//     spi.imuRead(imu, 0x03, &rb, 1);
//     std::cout << "SLV0_SUBADD = 0x" << std::hex << (int)rb << std::dec << '\n';
//     spi.imuRead(imu, 0x04, &rb, 1);
//     std::cout << "SLV0_CONFIG = 0x" << std::hex << (int)rb << std::dec << '\n';

//     // return to normal bank
//     val = 0x00;
//     spi.imuWrite(imu, 0x01, &val, 1);
//     std::this_thread::sleep_for(std::chrono::milliseconds(5));

//     // enable embedded functions
//     val = 0x04;
//     spi.imuWrite(imu, 0x19, &val, 1);  // CTRL10_C

//     // enable sensor hub + pull-ups
//     val = 0x09;
//     spi.imuWrite(imu, 0x1A, &val, 1);  // MASTER_CONFIG

//     // enable accel at 104Hz ±2g
//     val = 0x40;
//     spi.imuWrite(imu, 0x10, &val, 1);  // CTRL1_XL

//     // enable gyro at 104Hz ±2000dps
//     val = 0x4C;
//     spi.imuWrite(imu, 0x11, &val, 1);  // CTRL2_G

//     std::this_thread::sleep_for(std::chrono::milliseconds(50));

//     // verify
//     spi.imuRead(imu, 0x19, &rb, 1);
//     std::cout << "CTRL10_C      = 0x" << std::hex << (int)rb << std::dec << '\n';
//     spi.imuRead(imu, 0x1A, &rb, 1);
//     std::cout << "MASTER_CONFIG = 0x" << std::hex << (int)rb << std::dec << '\n';
//     spi.imuRead(imu, 0x10, &rb, 1);
//     std::cout << "CTRL1_XL      = 0x" << std::hex << (int)rb << std::dec << '\n';

//     std::cout << "Sensor hub init done\n" << std::flush;
// }

// int main()
// {
//     FtdiSpi spi;

//     FtdiSpi::Config cfg{};
//     cfg.clockHz        = 1'000'000;
//     cfg.latencyTimerMs = 2;
//     cfg.spiMode        = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS4 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     cfg.channelIndex   = 0;

//     if (spi.open(cfg) != FtdiSpi::Error::Ok)
//     {
//         std::cerr << "FTDI open failed: " << spi.lastErrorText() << '\n';
//         system("pause");
//         return 1;
//     }

//     std::cout << "FTDI opened\n";
//     std::cout << "Select IMU to calibrate (1=skull D5, 2=rod D6, 3=base D7): " << std::flush;

//     int imu_choice = 1;
//     std::cin >> imu_choice;

//     SharedState state{};
//     state.imu1_skull.cs_options = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS5 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.imu2_rod.cs_options   = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS6 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.imu3_base.cs_options  = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS7 | SPI_CONFIG_OPTION_CS_ACTIVELOW;

//     ImuModule* imu = nullptr;
//     std::string filename;
//     switch (imu_choice)
//     {
//         case 1: imu = &state.imu1_skull; filename = "mag_skull.csv"; break;
//         case 2: imu = &state.imu2_rod;   filename = "mag_rod.csv";   break;
//         case 3: imu = &state.imu3_base;  filename = "mag_base.csv";  break;
//         default:
//             std::cerr << "Invalid choice\n";
//             spi.close();
//             system("pause");
//             return 1;
//     }

//     init_sensor_hub(spi, *imu);

//     std::ofstream csv(filename);
//     csv << "mx,my,mz\n";

//     std::cout << "Saving to " << filename << '\n';
//     std::cout << "Rotate sensor through all orientations\n";
//     std::cout << "Press Enter to stop...\n" << std::flush;

//     HANDLE hStdin = GetStdHandle(STD_INPUT_HANDLE);
//     SetConsoleMode(hStdin, ENABLE_PROCESSED_INPUT);

//     constexpr float LSB_TO_UT = 0.1462f;
//     int sample_count = 0;

//     while (true)
//     {
//         if (WaitForSingleObject(hStdin, 0) == WAIT_OBJECT_0)
//         {
//             INPUT_RECORD rec;
//             DWORD read = 0;
//             ReadConsoleInputA(hStdin, &rec, 1, &read);
//             if (rec.EventType == KEY_EVENT &&
//                 rec.Event.KeyEvent.bKeyDown &&
//                 rec.Event.KeyEvent.wVirtualKeyCode == VK_RETURN)
//                 break;
//         }

//         // read gyro + accel
//         uint8_t buf[12] = {};
//         spi.imuRead(*imu, 0x22, buf, 12);

//         const int16_t gx = static_cast<int16_t>(buf[0]  | buf[1]  << 8);
//         const int16_t gy = static_cast<int16_t>(buf[2]  | buf[3]  << 8);
//         const int16_t gz = static_cast<int16_t>(buf[4]  | buf[5]  << 8);
//         const int16_t ax = static_cast<int16_t>(buf[6]  | buf[7]  << 8);
//         const int16_t ay = static_cast<int16_t>(buf[8]  | buf[9]  << 8);
//         const int16_t az = static_cast<int16_t>(buf[10] | buf[11] << 8);

//         // read mag from sensor hub output registers 0x2E
//         uint8_t mbuf[6] = {};
//         spi.imuRead(*imu, 0x2E, mbuf, 6);

//         const int16_t mx = static_cast<int16_t>(mbuf[0] | mbuf[1] << 8);
//         const int16_t my = static_cast<int16_t>(mbuf[2] | mbuf[3] << 8);
//         const int16_t mz = static_cast<int16_t>(mbuf[4] | mbuf[5] << 8);

//         const float fmx = mx * LSB_TO_UT;
//         const float fmy = my * LSB_TO_UT;
//         const float fmz = mz * LSB_TO_UT;

//         csv << fmx << ',' << fmy << ',' << fmz << '\n';
//         ++sample_count;

//         std::cout << "samples=" << sample_count
//                   << "  gyro: "  << gx << " " << gy << " " << gz
//                   << "  accel: " << ax << " " << ay << " " << az
//                   << "  mag: "   << fmx << " " << fmy << " " << fmz
//                   << '\n' << std::flush;

//         std::this_thread::sleep_for(std::chrono::milliseconds(50));
//     }

//     csv.close();
//     spi.close();

//     std::cout << "\nSaved " << sample_count << " samples to " << filename << '\n';
//     system("pause");
//     return 0;
// }





// /* ******************************************************

//     * odczytuje wszystkie dane z modułu ESP1 (oko) i stopniowo zwiększa komendę silnika
//     , prosty test ramp i poprawności odczytu danych z mikrokontrolera

// *********************************************************/ 

// #include <iostream>
// #include <iomanip>
// #include <chrono>
// #include <thread>
// #include <windows.h>

// #include "ftdi_spi.hpp"
// #include "shared_state.hpp"

// int main()
// {
//     FtdiSpi spi;

//     FtdiSpi::Config cfg{};
//     cfg.clockHz        = 500000;
//     cfg.latencyTimerMs = 2;
//     cfg.spiMode        = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS4 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     cfg.channelIndex   = 0;

//     SharedState state{};

//     state.esp1_neck.cs_options  = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS3 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.esp2_eye.cs_options   = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS4 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.imu1_skull.cs_options = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS5 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.imu2_rod.cs_options   = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS6 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.imu3_base.cs_options  = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS7 | SPI_CONFIG_OPTION_CS_ACTIVELOW;

//     if (spi.open(cfg) != FtdiSpi::Error::Ok)
//     {
//         std::cerr << "FTDI open failed: " << spi.lastErrorText() << '\n';
//         return 1;
//     }

//     int select = 999;
//     std::cout << "wybierz silnik" << '\n';
//     std::cin >> select;

//     char choice = 0;
//     int sign = 1;

//     std::cout << "wybierz kierunek n negatywny lub p pozytywny" << '\n';
//     std::cin >> choice;

//     if (choice == 'p')
//     {
//         sign = 1;
//     }
//     else if (choice == 'n')
//     {
//         sign = -1;
//     }
//     else
//     {
//         sign = 0;
//         std::cerr << "Invalid sign\n";
//         spi.close();
//         return 1;
//     }

//     if (select < 0 || select >= MOTOR_COUNT)
//     {
//         std::cerr << "Invalid motor index\n";
//         spi.close();
//         return 1;
//     }


//     HANDLE hStdin = GetStdHandle(STD_INPUT_HANDLE);

//     SetConsoleMode(hStdin, ENABLE_PROCESSED_INPUT);


//     for (int j = 0; j < 1500; j += 1)
//     {
//         if (WaitForSingleObject(hStdin, 0) == WAIT_OBJECT_0)
//         {
//             INPUT_RECORD rec;
//             DWORD read = 0;

//             ReadConsoleInputA(hStdin, &rec, 1, &read);

//             if (rec.EventType == KEY_EVENT &&
//                 rec.Event.KeyEvent.bKeyDown &&
//                 rec.Event.KeyEvent.wVirtualKeyCode == VK_RETURN)
//                 break;
//         }


//         state.esp1_neck.tx.motor[select] = (float)(j * sign);

//         spi.transferEsp(state.esp1_neck);

//         std::cout << "flags: ";
//         for (int i = 0; i < FLAGS_COUNT; ++i)
//             std::cout << (int)state.esp1_neck.rx.flags[i] << " ";

//         std::cout << "\nencoder: ";
//         for (int i = 0; i < ENCODER_COUNT; ++i)
//             std::cout << state.esp1_neck.rx.encoder[i] << " ";

//         std::cout << "\nanalog: ";
//         for (int i = 0; i < ANALOG_COUNT; ++i)
//             std::cout << state.esp1_neck.rx.analog[i] << " ";

//         std::cout << "\n j :" << j;

//         std::cout << "\n---\n";

//         std::this_thread::sleep_for(std::chrono::milliseconds(33));
//     }


//     // wysłanie samych zer przed zamknięciem

//     for (int i = 0; i < SERVO_COUNT; ++i)
//         state.esp1_neck.tx.servo[i] = 0.0f;

//     for (int i = 0; i < MOTOR_COUNT; ++i)
//         state.esp1_neck.tx.motor[i] = 0.0f;

//     for (int i = 0; i < LED_COUNT; ++i)
//         state.esp1_neck.tx.led[i] = 0.0f;



//     spi.transferEsp(state.esp1_neck);

//         for (int i = 0; i < SERVO_COUNT; ++i)
//         state.esp2_eye.tx.servo[i] = 0.0f;

//     for (int i = 0; i < MOTOR_COUNT; ++i)
//         state.esp2_eye.tx.motor[i] = 0.0f;

//     for (int i = 0; i < LED_COUNT; ++i)
//         state.esp2_eye.tx.led[i] = 0.0f;


//     spi.transferEsp(state.esp2_eye);

    




//     std::cout << "flags: ";
//     for (int i = 0; i < FLAGS_COUNT; ++i)
//         std::cout << (int)state.esp1_neck.rx.flags[i] << " ";

//     std::cout << "\nencoder: ";
//     for (int i = 0; i < ENCODER_COUNT; ++i)
//         std::cout << state.esp1_neck.rx.encoder[i] << " ";

//     std::cout << "\nanalog: ";
//     for (int i = 0; i < ANALOG_COUNT; ++i)
//         std::cout << state.esp1_neck.rx.analog[i] << " ";

//     std::cout << "\n---\n";

//     std::this_thread::sleep_for(std::chrono::milliseconds(33));

//     spi.close();

//     system("pause");
//     return 0;
// }



// /* ******************************************************

//     * odczytuje wszystkie dane z modułu ESP1 (neck) oraz wysyła zadaną wartość, polecenia w zamkniętej pętli regulacji.

// *********************************************************/ 

// #include <iostream>
// #include <iomanip>
// #include <chrono>
// #include <thread>
// #include <windows.h>

// #include "ftdi_spi.hpp"
// #include "shared_state.hpp"

// int main()
// {
//     FtdiSpi spi;

//     FtdiSpi::Config cfg{};
//     cfg.clockHz        = 500000;
//     cfg.latencyTimerMs = 2;
//     cfg.spiMode        = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS4 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     cfg.channelIndex   = 0;

//     SharedState state{};

//     state.esp1_neck.cs_options  = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS3 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.esp2_eye.cs_options   = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS4 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.imu1_skull.cs_options = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS5 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.imu2_rod.cs_options   = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS6 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.imu3_base.cs_options  = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS7 | SPI_CONFIG_OPTION_CS_ACTIVELOW;

//     if (spi.open(cfg) != FtdiSpi::Error::Ok)
//     {
//         std::cerr << "FTDI open failed: " << spi.lastErrorText() << '\n';
//         return 1;
//     }

//     int select = 999;
//     std::cout << "wybierz silnik" << '\n';
//     std::cin >> select;

//         if (select < 0 || select >= MOTOR_COUNT)
//     {
//         std::cerr << "Invalid motor index\n";
//         spi.close();
//         return 1;
//     }

//     int val = 0;

//     std::cout << "wybierz wartość" << '\n';
//     std::cin >> val ;


//     HANDLE hStdin = GetStdHandle(STD_INPUT_HANDLE);
//     SetConsoleMode(hStdin, ENABLE_PROCESSED_INPUT);


//     while(true)
//     {
//         if (WaitForSingleObject(hStdin, 0) == WAIT_OBJECT_0)
//         {
//             INPUT_RECORD rec;
//             DWORD read = 0;

//             ReadConsoleInputA(hStdin, &rec, 1, &read);

//             if (rec.EventType == KEY_EVENT &&
//                 rec.Event.KeyEvent.bKeyDown &&
//                 rec.Event.KeyEvent.wVirtualKeyCode == VK_RETURN)
//                 break;
//         }


//         state.esp1_neck.tx.motor[select] = (float)(val);

//         spi.transferEsp(state.esp1_neck);

//         std::cout << "flags: ";
//         for (int i = 0; i < FLAGS_COUNT; ++i)
//             std::cout << (int)state.esp1_neck.rx.flags[i] << " ";

//         std::cout << "\nencoder: ";
//         for (int i = 0; i < ENCODER_COUNT; ++i)
//             std::cout << state.esp1_neck.rx.encoder[i] << " ";

//         std::cout << "\nanalog: ";
//         for (int i = 0; i < ANALOG_COUNT; ++i)
//             std::cout << state.esp1_neck.rx.analog[i] << " ";


//         std::cout << "\n---\n";

//         std::this_thread::sleep_for(std::chrono::milliseconds(33));
//     }

//     // wysłanie samych zer przed zamknięciem

//     for (int i = 0; i < SERVO_COUNT; ++i)
//         state.esp1_neck.tx.servo[i] = 0.0f;

//     for (int i = 0; i < MOTOR_COUNT; ++i)
//         state.esp1_neck.tx.motor[i] = 0.0f;

//     for (int i = 0; i < LED_COUNT; ++i)
//         state.esp1_neck.tx.led[i] = 0.0f;



//     spi.transferEsp(state.esp1_neck);

//         for (int i = 0; i < SERVO_COUNT; ++i)
//         state.esp2_eye.tx.servo[i] = 0.0f;

//     for (int i = 0; i < MOTOR_COUNT; ++i)
//         state.esp2_eye.tx.motor[i] = 0.0f;

//     for (int i = 0; i < LED_COUNT; ++i)
//         state.esp2_eye.tx.led[i] = 0.0f;


//     spi.transferEsp(state.esp2_eye);

    
//     std::cout << "flags: ";
//     for (int i = 0; i < FLAGS_COUNT; ++i)
//         std::cout << (int)state.esp1_neck.rx.flags[i] << " ";

//     std::cout << "\nencoder: ";
//     for (int i = 0; i < ENCODER_COUNT; ++i)
//         std::cout << state.esp1_neck.rx.encoder[i] << " ";

//     std::cout << "\nanalog: ";
//     for (int i = 0; i < ANALOG_COUNT; ++i)
//         std::cout << state.esp1_neck.rx.analog[i] << " ";

//     std::cout << "\n---\n";

//     std::this_thread::sleep_for(std::chrono::milliseconds(33));

//     spi.close();

//     system("pause");
//     return 0;
// }

// /* ******************************************************

//     * odczytuje wszystkie dane z modułu ESP2 (eye) oraz wysyła zadaną wartość, polecenia w zamkniętej pętli regulacji.

// *********************************************************/ 

// #include <iostream>
// #include <iomanip>
// #include <chrono>
// #include <thread>
// #include <windows.h>

// #include "ftdi_spi.hpp"
// #include "shared_state.hpp"

// int main()
// {
//     FtdiSpi spi;

//     FtdiSpi::Config cfg{};
//     cfg.clockHz        = 500000;
//     cfg.latencyTimerMs = 2;
//     cfg.spiMode        = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS4 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     cfg.channelIndex   = 0;

//     SharedState state{};

//     state.esp1_neck.cs_options  = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS3 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.esp2_eye.cs_options   = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS4 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.imu1_skull.cs_options = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS5 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.imu2_rod.cs_options   = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS6 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
//     state.imu3_base.cs_options  = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS7 | SPI_CONFIG_OPTION_CS_ACTIVELOW;

//     if (spi.open(cfg) != FtdiSpi::Error::Ok)
//     {
//         std::cerr << "FTDI open failed: " << spi.lastErrorText() << '\n';
//         return 1;
//     }

//     int select = 999;
//     std::cout << "wybierz silnik" << '\n';
//     std::cin >> select;

//     if (select < 0 || select >= MOTOR_COUNT)
//     {
//         std::cerr << "Invalid motor index\n";
//         spi.close();
//         return 1;
//     }

//     int val = 0;

//     std::cout << "wybierz wartość" << '\n';
//     std::cin >> val;


//     HANDLE hStdin = GetStdHandle(STD_INPUT_HANDLE);
//     SetConsoleMode(hStdin, ENABLE_PROCESSED_INPUT);


//     while(true)
//     {
//         if (WaitForSingleObject(hStdin, 0) == WAIT_OBJECT_0)
//         {
//             INPUT_RECORD rec;
//             DWORD read = 0;

//             ReadConsoleInputA(hStdin, &rec, 1, &read);

//             if (rec.EventType == KEY_EVENT &&
//                 rec.Event.KeyEvent.bKeyDown &&
//                 rec.Event.KeyEvent.wVirtualKeyCode == VK_RETURN)
//                 break;
//         }

//         state.esp2_eye.tx.motor[select] = (float)(val);

//         spi.transferEsp(state.esp2_eye);

//         std::cout << "flags: ";
//         for (int i = 0; i < FLAGS_COUNT; ++i)
//             std::cout << (int)state.esp2_eye.rx.flags[i] << " ";

//         std::cout << "\nencoder: ";
//         for (int i = 0; i < ENCODER_COUNT; ++i)
//             std::cout << state.esp2_eye.rx.encoder[i] << " ";

//         std::cout << "\nanalog: ";
//         for (int i = 0; i < ANALOG_COUNT; ++i)
//             std::cout << state.esp2_eye.rx.analog[i] << " ";

//         std::cout << "\n---\n";

//         std::this_thread::sleep_for(std::chrono::milliseconds(33));
//     }

//     // wysłanie samych zer przed zamknięciem

//     for (int i = 0; i < SERVO_COUNT; ++i)
//         state.esp1_neck.tx.servo[i] = 0.0f;

//     for (int i = 0; i < MOTOR_COUNT; ++i)
//         state.esp1_neck.tx.motor[i] = 0.0f;

//     for (int i = 0; i < LED_COUNT; ++i)
//         state.esp1_neck.tx.led[i] = 0.0f;

//     spi.transferEsp(state.esp1_neck);

//     for (int i = 0; i < SERVO_COUNT; ++i)
//         state.esp2_eye.tx.servo[i] = 0.0f;

//     for (int i = 0; i < MOTOR_COUNT; ++i)
//         state.esp2_eye.tx.motor[i] = 0.0f;

//     for (int i = 0; i < LED_COUNT; ++i)
//         state.esp2_eye.tx.led[i] = 0.0f;

//     spi.transferEsp(state.esp2_eye);

//     std::cout << "flags: ";
//     for (int i = 0; i < FLAGS_COUNT; ++i)
//         std::cout << (int)state.esp2_eye.rx.flags[i] << " ";

//     std::cout << "\nencoder: ";
//     for (int i = 0; i < ENCODER_COUNT; ++i)
//         std::cout << state.esp2_eye.rx.encoder[i] << " ";

//     std::cout << "\nanalog: ";
//     for (int i = 0; i < ANALOG_COUNT; ++i)
//         std::cout << state.esp2_eye.rx.analog[i] << " ";

//     std::cout << "\n---\n";

//     std::this_thread::sleep_for(std::chrono::milliseconds(33));

//     spi.close();

//     system("pause");
//     return 0;
// }


