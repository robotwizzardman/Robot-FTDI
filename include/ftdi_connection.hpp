#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include "ftdi_spi.hpp"
#include "magnetometer_data.hpp"
#include "magnetometer_calibration_store.hpp"
#include "imu_orientation.hpp"
#include "magnetometer_moving_average.hpp"
#include "motion_control.hpp"
#include "imu_debug_writer.hpp"

class FtdiConnection
{
public:
    bool diagnosticsEnabled() const { return diagnosticsEnabled_.load(); }
    void setDiagnosticsEnabled(bool enabled) { diagnosticsEnabled_.store(enabled); }
    MotionControl::View motionView() { std::lock_guard<std::mutex> lock(mutex_); return motionView_; }
    void setJogPwm(int a,int v) {std::lock_guard<std::mutex> lock(mutex_);if(a>=0 && a<16) pendingJogPwm_[a]=std::clamp(v,0,4095);}
    void setHoming(int i,double v) {std::lock_guard<std::mutex> lock(mutex_);if(MotionControl::validHoming(i,v)) pendingHoming_[i]=v;}
    void setTensionPhaseSeconds(int phase,double value) {
        std::lock_guard<std::mutex> lock(mutex_);
        if(phase>=0 && phase<2 && std::isfinite(value) && value>0 && !motionView_.procedure && !motionView_.moving && !motionView_.jogging)
            pendingTensionPhaseSeconds_[phase]=value;
    }
    void setTensionCycles(int value) {
        std::lock_guard<std::mutex> lock(mutex_);
        if(value>0 && value<=(INT_MAX-2)/2 && !motionView_.procedure && !motionView_.moving && !motionView_.jogging)
            pendingTensionCycles_=value;
    }
    void setTensionPwm(int phase,int value) {
        std::lock_guard<std::mutex> lock(mutex_);
        if(phase>=0 && phase<2 && !motionView_.procedure && !motionView_.moving && !motionView_.jogging)
            pendingTensionPwm_[phase]=std::clamp(value,-4095,4095);
    }
    void requestPose(const RobotState& pose) { std::lock_guard<std::mutex> lock(mutex_); if (motionView_.connected && !motionView_.procedure && !motionView_.jogging) pendingPose_=pose; }
    void requestHoming(MotionControl::Mode mode) { std::lock_guard<std::mutex> lock(mutex_); if (motionView_.connected && !motionView_.procedure && !motionView_.moving && !motionView_.jogging) pendingProcedure_=mode; }
    void setMaxSpeed(int a,double value) {std::lock_guard<std::mutex> lock(mutex_);if(a>=0 && a<16 && std::isfinite(value) && value>0) pendingSpeed_[a]=value;}
    void adjustOffset(int a,double delta) {std::lock_guard<std::mutex> lock(mutex_);if(a>=0 && a<16 && !motionView_.procedure && !motionView_.moving && !motionView_.jogging) pendingOffset_[a]+=delta;}
    void invertAxis(int a) { std::lock_guard<std::mutex> lock(mutex_); if (!motionView_.procedure && !motionView_.moving && !motionView_.jogging) pendingInvert_=a; }
    void requestManualEyes() { std::lock_guard<std::mutex> lock(mutex_); if (motionView_.connected && !motionView_.procedure && !motionView_.moving && !motionView_.jogging) pendingManualStart_=true; }
    void manualNext() { std::lock_guard<std::mutex> lock(mutex_); pendingManualNext_=true; }
    void cancelManual() { std::lock_guard<std::mutex> lock(mutex_); pendingManualCancel_=true; }
    void requestJog(uint16_t axes, bool up, bool down) { std::lock_guard<std::mutex> lock(mutex_); pendingJogAxes_=axes; pendingJogDirection_=up==down?0:(up?1:-1); jogRequestTime_=std::chrono::steady_clock::now(); }
    enum class State { Disconnected, Offline, Online };
    struct EspStatus {
        // Set only after the new ESP status protocol has validated a reply.
        bool synchronized = false;
        std::uint8_t errors = 0;
        bool responding = false;
        std::string localError;
        bool replySeen=false;
        std::array<std::uint8_t,8> rawStatus{};
        std::array<std::array<std::uint8_t,2>,10> indexLog{}; // PC sent / ESP received, after lock
        std::uint8_t warnings=0;    // transient warnings reported by the ESP (rejected PC frames)
        bool replyRejected=false;   // the PC rejected a reply of this ESP within the last second
        int indexLogCount=0;
        std::chrono::steady_clock::time_point lastValidReply{}; // empty: none since the last reset
        bool resetReasonKnown=false;
        std::uint8_t resetReason=0, unexpectedResetReason=0; // esp_reset_reason_t values
        EspExchange exchange{};
    };
    void requestEspReset(int i) {
        std::lock_guard<std::mutex> lock(mutex_);
        if(i>=0 && i<2 && status_.state==State::Online) pendingEspReset_[i]=true;
    }
    struct Snapshot
    {
        State state = State::Disconnected;
        std::string error;
        std::uint64_t revision = 0;
        std::array<EspStatus, 2> esp{}; // neck, eye; legacy replies do not prove readiness
    };

    struct Calibration {
        std::array<unsigned, 3> count{};
        std::array<int, 3> imu{}; // 0: unconfigured, 1: unchanged/error, 2: changing
        std::array<bool, 3> selected{{true, true, true}};
        bool ready = false, recording = false, full = false, complete = false;
        bool fitting = false;
        std::array<bool, 3> calibrated{};
        std::array<double, 3> magneticNorm{};
        std::array<bool, 3> magneticNormValid{};
        int smoothingSamples = 33;
        unsigned index = 0;
        std::string message;
        bool canFit() const {
            if (!ready || recording || fitting) return false;
            bool any = false;
            for (int i = 0; i < 3; ++i) if (selected[i]) {
                any = true;
                if (count[i] < 6) return false;
            }
            return any;
        }
    };
    // Last reading of one IMU, for the GUI tooltip. Raw counts in robot axes.
    struct ImuInfo {
        bool configured = false;  // configuration writes sent (no readback)
        bool read = false;        // last SPI read succeeded
        int samples = 0;          // readings since Online
        std::array<std::int32_t, 3> accel{}, gyro{}, mag{};
        bool accelChanging = false, gyroChanging = false, magChanging = false; // vs. previous reading
        double magUnchangedMs = 0;
        std::string error;        // configuration / read / orientation
        int whoAmICount = 0;      // WHO_AM_I reads since Online
        std::uint8_t whoAmI = 0;  // last WHO_AM_I value (0x69 / 0x6A expected)
        int reinitCount = 0;      // reconfigurations after a power loss (contactors off)
        std::chrono::steady_clock::time_point lastReinit{};
    };
    std::array<ImuInfo, 3> imuInfo() { std::lock_guard<std::mutex> lock(mutex_); return imuInfo_; }
    struct JointMeasurement {
        glm::dvec3 degrees{0.0};
        bool calibrated = false;
        bool valid = false;
        std::string reason;
    };
    struct Measurements { JointMeasurement head, neck; };
    Measurements measurements() {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = std::chrono::steady_clock::now();
        auto joint = [&](int parent, int child) {
            JointMeasurement result;
            const char* names[] = {"base", "neck", "head"};
            result.calibrated = calibration_.calibrated[parent] && calibration_.calibrated[child];
            result.valid = result.calibrated && status_.state == State::Online
                && orientationValid_[parent] && orientationValid_[child]
                && now - orientationTime_[parent] < std::chrono::milliseconds(250)
                && now - orientationTime_[child] < std::chrono::milliseconds(250);
            if (result.valid) result.degrees = imu::relativeDegrees(orientation_[parent], orientation_[child]);
            else if (result.calibrated) {
                if (status_.state != State::Online) result.reason = "FTDI Offline / disconnected";
                else for (int i : {parent, child}) {
                    if (!orientationValid_[i]) {
                        result.reason += std::string(names[i]) + ": " + orientationError_[i] + "; ";
                    } else if (now - orientationTime_[i] >= std::chrono::milliseconds(250)) {
                        result.reason += std::string(names[i]) + ": wiek pomiaru "
                            + std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(now-orientationTime_[i]).count()) + " ms; ";
                    }
                }
            }
            return result;
        };
        return {joint(1, 2), joint(0, 1)};
    }
    void setSmoothingSamples(int samples) {
        std::lock_guard<std::mutex> lock(mutex_);
        calibration_.smoothingSamples = std::clamp(samples, 1, imu::MagnetometerMovingAverage::maxWindowSize);
    }
    void reevaluate() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!calibration_.canFit() || clearRequested_) return;
        fitSelection_ = calibration_.selected;
        fitRequested_ = true; calibration_.fitting = true;
        calibration_.message = "Obliczanie kalibracji...";
    }
    Calibration calibration() {
        std::lock_guard<std::mutex> lock(mutex_);
        auto result = calibration_;
        const auto now = std::chrono::steady_clock::now();
        for (int i = 0; i < 3; ++i)
            result.magneticNormValid[i] = result.magneticNormValid[i] && result.calibrated[i]
                && status_.state == State::Online
                && now - orientationTime_[i] < std::chrono::milliseconds(250);
        return result;
    }
    void selectPlot(int i) { std::lock_guard<std::mutex> lock(mutex_); if (!calibration_.recording && !calibration_.fitting && !clearRequested_) { calibration_.selected[i] = !calibration_.selected[i]; refreshFull(); } }
    void setIndex(unsigned index) { std::lock_guard<std::mutex> lock(mutex_); if (!calibration_.recording && !calibration_.fitting && calibration_.full) { calibration_.index = std::min(index, magnetometer::capacity - 1); calibration_.complete = false; } }
    void toggleRecording() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!calibration_.ready || calibration_.fitting || clearRequested_ || status_.state != State::Online) return;
        if (!calibration_.selected[0] && !calibration_.selected[1] && !calibration_.selected[2]) return;
        if (!calibration_.recording && calibration_.complete) { calibration_.index = 0; calibration_.complete = false; }
        calibration_.recording = !calibration_.recording;
    }
    void clearSelected() { std::lock_guard<std::mutex> lock(mutex_); if (!calibration_.recording && !calibration_.fitting) clearRequested_ = true; }
    void copyPlots(std::array<magnetometer::Plot, 3>& plots, std::uint64_t& revision) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (revision != plotsRevision_) { plots = plots_; revision = plotsRevision_; }
    }

    ~FtdiConnection() { stop(); }

    void start()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (worker_.joinable()) return;
        stopping_ = false;
        worker_ = std::thread(&FtdiConnection::run, this);
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        wake_.notify_all();
        if (worker_.joinable()) worker_.join();
    }

    Snapshot snapshot()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return status_;
    }

    void toggle(std::uint64_t displayedRevision)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_ || status_.state == State::Disconnected || status_.revision != displayedRevision) return;
        status_.state = status_.state == State::Offline ? State::Online : State::Offline;
        pendingEspReset_={};
        for(auto& esp:status_.esp) {esp.responding=false;esp.synchronized=false;}
        ++status_.revision;
        if (status_.state != State::Online) { calibration_.recording = false; calibration_.imu = {}; imuInfo_ = {}; }
    }

private:
    void invalidateFit(int i) {
        fits_[i].reset(); filters_[i].reset(); magneticFilters_[i].reset();
        std::lock_guard<std::mutex> lock(mutex_);
        calibration_.calibrated[i] = false; orientationValid_[i] = false;
    }
    void refreshFull() {
        bool any = false, full = true;
        for (int i = 0; i < 3; ++i) if (calibration_.selected[i]) { any = true; full &= calibration_.count[i] == magnetometer::capacity; }
        calibration_.full = any && full;
    }
    void closeFiles() {
        for (auto& data : data_) if (!data.close()) { std::lock_guard<std::mutex> lock(mutex_); calibration_.message = data.error; }
    }
    void publishPlots() {
        for (auto& data : data_) data.statistics();
        std::lock_guard<std::mutex> lock(mutex_);
        for (int i = 0; i < 3; ++i) {
            plots_[i] = data_[i].plot;
            data_[i].plot.recent.fill(false);
        }
        ++plotsRevision_;
    }
    void publish(State state, const std::string& error = {})
    {
        std::lock_guard<std::mutex> lock(mutex_);
        status_.state = state;
        if (state != State::Online) { calibration_.imu = {}; calibration_.recording = false; imuInfo_ = {}; }
        status_.error = error;
        ++status_.revision;
    }

    bool wait(std::chrono::milliseconds duration)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        // A nonpositive duration is only a stop check. On this Windows runtime,
        // wait_for(0ms) can still suspend the thread for a scheduler tick.
        if (duration <= std::chrono::milliseconds::zero()) return stopping_;
        return wake_.wait_for(lock, duration, [this] { return stopping_; });
    }

    void run()
    {
        using Clock = std::chrono::steady_clock;
        using namespace std::chrono_literals;
        const char* paths[] = {"mag_base.csv", "mag_rod.csv", "mag_skull.csv"};
        const char* fitPaths[] = {"mag_base.calibration", "mag_rod.calibration", "mag_skull.calibration"};
        const char* sensorNames[] = {"base", "neck", "head"};
        ImuDebugWriter debug;
        ImuDebugWriter timing("ftdi_timing.csv", true);
        EspDebugWriter espDebug("esp_debug.csv");
        bool diagnosticsActive = false;
        const auto debugStart = Clock::now();
        const auto debugSession = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        const double missing = std::numeric_limits<double>::quiet_NaN();
        for (int i = 0; i < 3; ++i) {
            const bool ok = data_[i].load(paths[i]);
            if (ok) fits_[i] = magnetometer::loadCalibration(fitPaths[i], data_[i].plot);
            std::lock_guard<std::mutex> lock(mutex_);
            calibration_.count[i] = data_[i].plot.count;
            calibration_.calibrated[i] = bool(fits_[i]);
            if (!ok) calibration_.message = data_[i].error;
        }
        { std::lock_guard<std::mutex> lock(mutex_); calibration_.ready = true; refreshFull(); }
        publishPlots();
        FtdiSpi spi;
        SharedState hardwareState{};
        ImuModule* modules[] = {&hardwareState.imu3_base, &hardwareState.imu2_rod, &hardwareState.imu1_skull};
        std::array<bool, 3> configured{}, previousValid{};
        std::array<std::array<std::int32_t, 3>, 3> previous{};
        bool wasOnline = false, wasRecording = false, overwrite = false;
        unsigned attempts = 0;
        auto next = Clock::now(), nextProbe = next, nextPlot = next + 2s;
        std::uint64_t onlineRevision = 0;
        std::array<Clock::time_point, 3> lastSample{}, lastMagChange{};
        // IMU configuration runs in phases (FtdiSpi::imuConfigPhase): one phase per cycle and
        // one IMU at a time, so the waits fall between cycles and no cycle blocks.
        // Triggers: Online (all three in turn); WHO_AM_I not answered (absent / unpowered,
        // retried); accel and gyro exactly 0 for 5 readings (lost power and configuration).
        std::array<int, 3> zeroReads{};
        std::array<bool, 3> needConfig{}, everConfigured{};
        std::array<Clock::time_point, 3> nextConfig{};
        std::array<Clock::duration, 3> configDelay{};
        int configImu = -1;              // IMU being configured, -1: none
        std::size_t configPhase = 0;     // next phase of configImu
        Clock::time_point configReadyAt{};
        bool configAfterZero = false;    // the running configuration follows a power loss
        // Reconfiguration of a stuck magnetometer: earliest next attempt and back-off.
        std::array<Clock::time_point, 3> nextMagConfig{};
        std::array<Clock::duration, 3> magConfigDelay{};
        // imu_debug.csv: every reading and every configuration event of every IMU,
        // independent of the state of the other IMUs.
        auto imuRecord = [&](int i, bool ok, const std::string& text) {
            ImuDebugWriter::Record r;
            r.session = debugSession; r.revision = onlineRevision; r.cycle = attempts; r.sensor = unsigned(i);
            r.time = std::chrono::duration<double, std::milli>(Clock::now() - debugStart).count();
            r.valid = ok; r.vectors.fill(missing); r.norm = r.smoothNorm = missing;
            std::snprintf(r.error.data(), r.error.size(), "%s", text.c_str());
            return r;
        };
        auto logImuEvent = [&](int i, bool ok, const std::string& text, unsigned value = 0) {
            if (!diagnosticsEnabled_.load()) return;
            auto r = imuRecord(i, ok, text);
            r.bytes[0] = value;
            debug.push(r);
        };
        while (!wait(0ms)) {
            const bool collect = diagnosticsEnabled_.load();
            if (collect != diagnosticsActive) {
                diagnosticsActive = collect;
                if (collect) {
                    spi.timingSink = [&](const char* op, unsigned cs, unsigned reg, size_t bytes, FT_STATUS status, double ms) {
                        ImuDebugWriter::Record r;
                        r.session = debugSession; r.revision = onlineRevision; r.cycle = attempts;
                        r.time = std::chrono::duration<double, std::milli>(Clock::now()-debugStart).count();
                        r.dt = ms; r.bytes[0] = cs; r.bytes[1] = reg; r.bytes[2] = unsigned(bytes); r.bytes[3] = unsigned(status);
                        std::snprintf(r.error.data(), r.error.size(), "%s", op);
                        timing.push(r);
                    };
                    motion_.debugSink = [&](EspDebugWriter::Record& r) {
                        r.session = debugSession; r.revision = onlineRevision; r.cycle = attempts;
                        r.time = std::chrono::duration<double, std::milli>(Clock::now()-debugStart).count();
                        espDebug.push(r);
                    };
                } else { spi.timingSink = {}; motion_.debugSink = {}; debug.flush(); timing.flush(); espDebug.flush(); }
            }
            const auto diagnosticStart = collect ? Clock::now() : Clock::time_point{};
            try {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    for(int a=0;a<16;++a) if(pendingSpeed_[a]) {motion_.setMaxSpeed(a,*pendingSpeed_[a]);pendingSpeed_[a].reset();}
                    for(int a=0;a<16;++a) if(pendingJogPwm_[a]) {motion_.setJogPwm(a,*pendingJogPwm_[a]);pendingJogPwm_[a].reset();}
                    for(int i=0;i<12;++i) if(pendingHoming_[i]) {motion_.setHoming(i,*pendingHoming_[i]);pendingHoming_[i].reset();}
                    for(int phase=0;phase<2;++phase) if(pendingTensionPwm_[phase]) {motion_.setTensionPwm(phase,*pendingTensionPwm_[phase]);pendingTensionPwm_[phase].reset();}
                    for(int phase=0;phase<2;++phase) if(pendingTensionPhaseSeconds_[phase]) {motion_.setTensionPhaseSeconds(phase,*pendingTensionPhaseSeconds_[phase]);pendingTensionPhaseSeconds_[phase].reset();}
                    if(pendingTensionCycles_) {motion_.setTensionCycles(*pendingTensionCycles_);pendingTensionCycles_.reset();}
                    for(int a=0;a<16;++a) if(pendingOffset_[a]!=0) {motion_.adjustOffset(a,pendingOffset_[a]);pendingOffset_[a]=0;}
                    if(pendingInvert_>=0) {motion_.invert(pendingInvert_);pendingInvert_=-1;}
                    if(pendingPose_) {motion_.desired(*pendingPose_);pendingPose_.reset();}
                    if(pendingProcedure_!=MotionControl::Mode::Idle) {motion_.start(pendingProcedure_);pendingProcedure_=MotionControl::Mode::Idle;}
                    if(Clock::now()-jogRequestTime_<200ms) motion_.jog(pendingJogAxes_,pendingJogDirection_==1,pendingJogDirection_==-1);
                    else motion_.jog(pendingJogAxes_,false,false);
                    if(pendingManualStart_) {motion_.startManualEyes();pendingManualStart_=false;}
                    if(pendingManualCancel_) {motion_.cancelManual();pendingManualCancel_=false;pendingManualNext_=false;}
                    if(pendingManualNext_) {motion_.manualNext();pendingManualNext_=false;}
                    motion_.manualJog(pendingJogAxes_,Clock::now()-jogRequestTime_<200ms?pendingJogDirection_:0);
                    motionView_=motion_.view;
                }
                bool clear = false;
                auto control = calibration();
                { std::lock_guard<std::mutex> lock(mutex_); clear = clearRequested_; clearRequested_ = false; }
                if (clear) {
                    for (int i = 0; i < 3; ++i) if (control.selected[i]) { invalidateFit(i); data_[i].clear(); }
                    { std::lock_guard<std::mutex> lock(mutex_);
                      for (int i = 0; i < 3; ++i) { calibration_.count[i] = data_[i].plot.count; if (!data_[i].error.empty()) calibration_.message = data_[i].error; }
                      calibration_.index = 0; calibration_.complete = false; refreshFull(); }
                    publishPlots(); control = calibration();
                }
                bool fit = false;
                std::array<bool, 3> selection{};
                { std::lock_guard<std::mutex> lock(mutex_); fit = fitRequested_; fitRequested_ = false; selection = fitSelection_; }
                if (fit) {
                    closeFiles();
                    std::string message;
                    for (int i = 0; i < 3; ++i) if (selection[i]) {
                        invalidateFit(i);
                        magnetometer::FitDiagnostics diagnostics;
                        if (data_[i].usable && data_[i].plot.count >= 6)
                            fits_[i] = magnetometer::fitAxisAlignedEllipsoid(data_[i].plot.points.data(), data_[i].plot.count, {}, &diagnostics);
                        message += std::string(sensorNames[i]) + ": ";
                        if (!fits_[i]) message += std::string(diagnostics.error ? diagnostics.error : "brak poprawnych danych") + ". ";
                        else if (!magnetometer::saveCalibration(fitPaths[i], data_[i].plot, *fits_[i]))
                            message += "OK, ale blad zapisu parametrow na dysku. ";
                        else {
                            message += "BVLS OK, RMS=" + std::to_string(fits_[i]->radialRms) + ". ";
                            if (fits_[i]->boundLimited) message += "Wynik na granicy ograniczen - przyblizony. ";
                        }
                    }
                    { std::lock_guard<std::mutex> lock(mutex_);
                      for (int i = 0; i < 3; ++i) calibration_.calibrated[i] = bool(fits_[i]);
                      calibration_.message = message; calibration_.fitting = false; }
                }
                if (Clock::now() >= nextPlot) { publishPlots(); nextPlot = Clock::now() + 2s; }
                if (wasRecording && !control.recording) { closeFiles(); wasRecording = false; }
                if (!spi.isOpen()) {
                    if (openRobot(spi, hardwareState) != FtdiSpi::Error::Ok) {
                        publish(State::Disconnected, spi.lastErrorText());
                        if (wait(1000ms)) break;
                        continue;
                    }
                    publish(motion_.mode==MotionControl::Mode::Move?State::Online:State::Offline); nextProbe = Clock::now();
                }
                if (Clock::now() >= nextProbe) {
                    nextProbe = Clock::now() + 500ms;
                    if (spi.checkConnection() != FtdiSpi::Error::Ok) {
                        motion_.disconnected();
                        publish(State::Disconnected, spi.lastErrorText()); closeFiles(); debug.flush(); spi.close();
                        wasOnline = wasRecording = false;
                        continue;
                    }
                }
                const auto status = snapshot();
                if (status.state != State::Online) {
                    if (wasOnline) { closeFiles(); debug.flush(); }
                    motion_.halt(spi,hardwareState);
                    {std::lock_guard<std::mutex> lock(mutex_);motionView_=motion_.view;}
                    wasOnline = wasRecording = false;
                    if (wait(33ms)) break;
                    next = Clock::now(); continue;
                }
                if (!wasOnline || onlineRevision != status.revision) {
                    closeFiles(); configured = {}; previousValid = {}; attempts = 0;
                    for (auto& filter : filters_) filter.reset();
                    for (auto& filter : magneticFilters_) filter.reset();
                    { std::lock_guard<std::mutex> lock(mutex_); orientationValid_ = {}; imuInfo_ = {};
                      orientationError_.fill("oczekiwanie na pomiar po konfiguracji"); }
                    lastSample.fill(Clock::now()); lastMagChange.fill(Clock::now());
                    // IMUs are configured in the following cycles (phased, see below).
                    zeroReads = {}; nextConfig = {}; configDelay.fill(2s);
                    needConfig.fill(true); everConfigured = {}; configImu = -1;
                    nextMagConfig = {}; magConfigDelay.fill(2s);
                    { std::lock_guard<std::mutex> lock(mutex_);
                      if (status_.revision == status.revision) calibration_.imu = {};
                      orientationError_.fill("konfiguracja w toku"); }
                    motion_.beginEsp();
                    onlineRevision = status.revision; wasOnline = true; next = Clock::now();
                }
                if (timing.failed() || timing.dropped()) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    calibration_.message = timing.failed() ? "Blad zapisu ftdi_timing.csv"
                        : "Przepelnienie bufora timing: " + std::to_string(timing.dropped());
                }
                if (espDebug.failed() || espDebug.dropped()) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    calibration_.message = espDebug.failed() ? "Blad zapisu esp_debug.csv"
                        : "Przepelnienie bufora esp_debug: " + std::to_string(espDebug.dropped());
                }
                if (debug.failed() || debug.dropped()) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    calibration_.message = debug.failed() ? "Blad zapisu imu_debug.csv"
                        : "Przepelnienie bufora debug; pominiete rekordy: " + std::to_string(debug.dropped());
                }
                std::array<magnetometer::Point, 3> points{};
                std::array<bool, 3> valid{};
                std::array<bool, 3> recordable{}; // sample good enough for the mag_*.csv recording
                ++attempts;
                for (int i = 0; i < 3; ++i) {
                    const auto current = snapshot();
                    if (current.state != State::Online || current.revision != onlineRevision || wait(0ms)) break;
                    // Preserve the original acquisition order: gyro/accel, then sensor hub.
                    std::uint8_t motion[12]{};
                    const auto motionResult = spi.imuRead(*modules[i], 0x22, motion, 12);
                    std::uint8_t bytes[6]{};
                    const bool magRead = spi.imuRead(*modules[i], 0x2E, bytes, 6) == FtdiSpi::Error::Ok;
                    const auto raw = decodeImuVector(*modules[i], bytes);
                    if (!configured[i]) {
                        // Not configured (configuration running / WHO_AM_I failed): the reading is
                        // only logged, nothing else uses it.
                        if (collect) {
                            auto r = imuRecord(i, magRead && motionResult == FtdiSpi::Error::Ok, "nieskonfigurowane");
                            for (int j = 0; j < 6; ++j) r.bytes[j] = bytes[j];
                            for (int j = 0; j < 12; ++j) r.bytes[6+j] = motion[j];
                            const auto g = decodeImuVector(*modules[i], motion);
                            const auto a = decodeImuVector(*modules[i], motion + 6);
                            for (int axis = 0; axis < 3; ++axis) {
                                r.vectors[axis] = raw[axis];
                                r.vectors[21+axis] = a[axis] * 0.000061;
                                r.vectors[24+axis] = g[axis] * 0.070;
                            }
                            debug.push(r);
                        }
                        continue;
                    }
                    valid[i] = magRead && motionResult == FtdiSpi::Error::Ok;
                    if (motionResult == FtdiSpi::Error::Ok) {
                        modules[i]->gyro_xyz = decodeImuVector(*modules[i], motion);
                        modules[i]->accel_xyz = decodeImuVector(*modules[i], motion + 6);
                        const std::array<std::int32_t, 3> zero{};
                        if (modules[i]->accel_xyz == zero && modules[i]->gyro_xyz == zero) ++zeroReads[i];
                        else { zeroReads[i] = 0; configDelay[i] = 2s; }
                    }
#ifdef MAGNETOMETER_ENABLE
                    if (valid[i]) modules[i]->mag_xyz = raw;
#endif
                    for (int axis = 0; axis < 3; ++axis)
                        points[i][axis] = raw[axis] * 0.1462f;
                    if (attempts % 15 == 0) {
                        std::lock_guard<std::mutex> lock(mutex_);
                        if (status_.state == State::Online && status_.revision == onlineRevision)
                            calibration_.imu[i] = valid[i] && previousValid[i] && raw != previous[i] ? 2 : 1;
                    }
                    const auto sampleTime = Clock::now();
                    if (valid[i] && (!previousValid[i] || raw != previous[i])) lastMagChange[i] = sampleTime;
                    if (valid[i] && previousValid[i] && raw != previous[i]) magConfigDelay[i] = 2s; // magnetometer alive
                    const double dt = std::chrono::duration<double>(sampleTime - lastSample[i]).count();
                    lastSample[i] = sampleTime;
                    double magneticNorm = 0;
                    const bool magneticNormValid = valid[i] && fits_[i].has_value();
                    if (magneticNormValid) {
                        const glm::dvec3 magnetic(points[i][0], points[i][1], points[i][2]);
                        magneticNorm = glm::length((magnetic - fits_[i]->center) / fits_[i]->semiAxes);
                    }
                    glm::dvec3 debugSmooth(missing);
                    bool orientationOk = false;
                    std::string orientationError;
                    if (!valid[i]) orientationError = std::string("blad odczytu SPI: ") + spi.lastErrorText();
                    else if (!fits_[i]) orientationError = "brak kalibracji";
                    else if (sampleTime - lastMagChange[i] >= 600ms) orientationError = "magnetometr nie zmienia danych przez 600 ms";
                    if (valid[i] && fits_[i] && sampleTime - lastMagChange[i] < 600ms) {
                        const auto& a = modules[i]->accel_xyz;
                        const auto& g = modules[i]->gyro_xyz;
                        // Matches unchanged CTRL1_XL=0x40 (+/-2g), CTRL2_G=0x4C (+/-2000 dps).
                        const glm::dvec3 accel = glm::dvec3(a[0], a[1], a[2]) * 0.000061;
                        const glm::dvec3 gyro = glm::dvec3(g[0], g[1], g[2]) * 0.070;
                        const glm::dvec3 mag(points[i][0], points[i][1], points[i][2]);
                        const glm::dvec3 smoothMag = magneticFilters_[i].update(mag, control.smoothingSamples);
                        debugSmooth = smoothMag;
                        orientationOk = filters_[i].update(accel, gyro, smoothMag, *fits_[i], dt);
                        if (!orientationOk) {
                            orientationError = filters_[i].error() ? filters_[i].error() : "blad filtra";
                            orientationError += " |a|=" + std::to_string(glm::length(accel)) + " g, |m|="
                                + std::to_string(glm::length((mag-fits_[i]->center)/fits_[i]->semiAxes))
                                + ", dt=" + std::to_string(dt*1000) + " ms";
                        }
                    }
                    if (collect) {
                        ImuDebugWriter::Record record;
                        record.session = debugSession; record.revision = onlineRevision;
                        record.cycle = attempts; record.sensor = unsigned(i);
                        record.time = std::chrono::duration<double, std::milli>(sampleTime-debugStart).count();
                        record.dt = dt*1000; record.k = control.smoothingSamples;
                        record.valid = valid[i]; record.calibrated = bool(fits_[i]); record.orientation = orientationOk;
                        record.unchanged = std::chrono::duration<double, std::milli>(sampleTime-lastMagChange[i]).count();
                        for (int j = 0; j < 6; ++j) record.bytes[j] = bytes[j];
                        for (int j = 0; j < 12; ++j) record.bytes[6+j] = motion[j];
                        int component = 0;
                        auto vector = [&](const glm::dvec3& v) {
                            for (int axis = 0; axis < 3; ++axis) record.vectors[component++] = v[axis];
                        };
                        const glm::dvec3 mag(points[i][0], points[i][1], points[i][2]);
                        const glm::dvec3 center = fits_[i] ? fits_[i]->center : glm::dvec3(missing);
                        const glm::dvec3 radii = fits_[i] ? fits_[i]->semiAxes : glm::dvec3(missing);
                        vector(glm::dvec3(raw[0],raw[1],raw[2]));
                        vector(mag); vector(center); vector(radii);
                        vector((mag-center)/radii); vector(debugSmooth); vector((debugSmooth-center)/radii);
                        const auto& a = modules[i]->accel_xyz;
                        const auto& g = modules[i]->gyro_xyz;
                        vector(valid[i] ? glm::dvec3(a[0],a[1],a[2])*0.000061 : glm::dvec3(missing));
                        vector(valid[i] ? glm::dvec3(g[0],g[1],g[2])*0.070 : glm::dvec3(missing));
                        vector(orientationOk ? imu::eulerDegrees(filters_[i].quaternion()) : glm::dvec3(missing));
                        std::snprintf(record.error.data(), record.error.size(), "%s", orientationError.c_str());
                        record.norm = magneticNormValid ? magneticNorm : missing;
                        record.smoothNorm = glm::length((debugSmooth-center)/radii);
                        debug.push(record);
                    }
                    if (!orientationOk) filters_[i].reset();
                    { std::lock_guard<std::mutex> lock(mutex_);
                      if (status_.state == State::Online && status_.revision == onlineRevision) {
                          orientationValid_[i] = orientationOk; orientationTime_[i] = sampleTime;
                          orientationError_[i] = orientationError;
                          calibration_.magneticNorm[i] = magneticNorm;
                          calibration_.magneticNormValid[i] = magneticNormValid;
                          if (orientationOk) orientation_[i] = filters_[i].quaternion();
                          auto& info = imuInfo_[i];
                          info.read = valid[i];
                          if (motionResult == FtdiSpi::Error::Ok) {
                              info.accelChanging = info.samples > 0 && modules[i]->accel_xyz != info.accel;
                              info.gyroChanging = info.samples > 0 && modules[i]->gyro_xyz != info.gyro;
                              info.accel = modules[i]->accel_xyz; info.gyro = modules[i]->gyro_xyz;
                          }
                          if (valid[i]) { info.magChanging = info.samples > 0 && raw != info.mag; info.mag = raw; }
                          info.magUnchangedMs = std::chrono::duration<double, std::milli>(sampleTime - lastMagChange[i]).count();
                          info.error = orientationError;
                          ++info.samples;
                      }
                    }
                    // Recording: SPI read OK, IMU powered and configured (accel / gyro not exactly 0),
                    // magnetometer not exactly 0 and changed since the previous reading (no duplicates).
                    recordable[i] = valid[i] && motionResult == FtdiSpi::Error::Ok && zeroReads[i] == 0
                        && raw != std::array<std::int32_t, 3>{} && previousValid[i] && raw != previous[i];
                    previous[i] = raw; previousValid[i] = valid[i];
                }
                if(snapshot().state!=State::Online || snapshot().revision!=onlineRevision) continue;
                std::array<bool,2> resetEsp{};
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    resetEsp=pendingEspReset_;pendingEspReset_={};
                }
                // Reset of one ESP does not affect the other one (status index: neck, eye; link: eye, neck).
                for(int i=0;i<2;++i) if(resetEsp[i]) motion_.beginEsp(1-i);
                const bool espOk=motion_.tick(spi,hardwareState);
                {std::lock_guard<std::mutex> lock(mutex_);motionView_=motion_.view;
                    for(int i=0;i<2;++i) {
                        const auto& link=motion_.espLinks[1-i];
                        status_.esp[i].synchronized=link.ready();status_.esp[i].errors=link.errors;
                        status_.esp[i].responding=link.responding;status_.esp[i].localError=link.localError;
                        status_.esp[i].replySeen=link.replySeen;status_.esp[i].rawStatus=link.rawStatus;
                        status_.esp[i].indexLog=link.indexLog;status_.esp[i].indexLogCount=link.indexLogCount;
                        status_.esp[i].warnings=link.espWarnings;status_.esp[i].replyRejected=link.rejectedRecently();
                        status_.esp[i].lastValidReply=link.lastValidReply;
                        status_.esp[i].resetReasonKnown=link.resetReasonKnown;
                        status_.esp[i].resetReason=link.resetReason;status_.esp[i].unexpectedResetReason=link.unexpectedResetReason;
                        status_.esp[i].exchange=(i==0?hardwareState.esp1_neck:hardwareState.esp2_eye).exchange;
                    }
                }
                if(!espOk) {
                    publish(State::Disconnected, "Blad transmisji ESP");
                    closeFiles();debug.flush();spi.close();wasOnline=wasRecording=false;
                    continue;
                }
                // Phased IMU configuration: at most one phase of one IMU per cycle.
                {
                    const auto now = Clock::now();
                    // An IMU that lost power reads accel and gyro exactly 0: configure it again.
                    for (int i = 0; i < 3; ++i)
                        if (configured[i] && zeroReads[i] >= 5 && now >= nextConfig[i] && !needConfig[i]) {
                            needConfig[i] = true; configured[i] = false; zeroReads[i] = 0;
                            logImuEvent(i, false, "akcelerometr i zyroskop = 0 przez 5 odczytow: rekonfiguracja");
                        }
                    // Magnetometer (LIS3MDL behind the sensor hub) stuck while the IMU itself works:
                    // configure the IMU again; repeated failures back off (2, 4, 8 ... 30 s).
                    for (int i = 0; i < 3; ++i)
                        if (configured[i] && zeroReads[i] == 0 && now - lastMagChange[i] >= 1s
                            && now >= nextConfig[i] && now >= nextMagConfig[i] && !needConfig[i]) {
                            needConfig[i] = true; configured[i] = false;
                            nextMagConfig[i] = now + magConfigDelay[i];
                            magConfigDelay[i] = std::min<Clock::duration>(magConfigDelay[i] * 2, 30s);
                            logImuEvent(i, false, "magnetometr bez zmian przez 1 s: rekonfiguracja");
                        }
                    auto finish = [&](int i, bool ok, const std::string& error, bool backoff) {
                        const auto done = Clock::now();
                        configImu = -1;
                        needConfig[i] = false;
                        configured[i] = ok;
                        nextConfig[i] = done + (backoff ? configDelay[i] : Clock::duration(1s));
                        if (!ok && backoff) configDelay[i] = std::min<Clock::duration>(configDelay[i] * 2, 30s);
                        filters_[i].reset(); magneticFilters_[i].reset();
                        previousValid[i] = false; zeroReads[i] = 0; lastMagChange[i] = done; lastSample[i] = done;
                        std::lock_guard<std::mutex> lock(mutex_);
                        if (status_.revision != onlineRevision) return;
                        calibration_.imu[i] = ok ? 1 : 0;
                        imuInfo_[i].configured = ok;
                        if (ok && configAfterZero) { ++imuInfo_[i].reinitCount; imuInfo_[i].lastReinit = done; }
                        if (!ok) orientationError_[i] = error;
                        imuInfo_[i].error = orientationError_[i];
                    };
                    auto logFinish = [&](int i, bool ok, const std::string& error, bool backoff) {
                        logImuEvent(i, ok, ok ? std::string("konfiguracja zakonczona") : error);
                        finish(i, ok, error, backoff);
                    };
                    // Not answering IMUs (WHO_AM_I) are retried: one cheap read, no configuration.
                    if (configImu < 0)
                        for (int i = 0; i < 3; ++i)
                            if (!configured[i] && !needConfig[i] && now >= nextConfig[i]) needConfig[i] = true;
                    if (configImu < 0) {
                        for (int i = 0; i < 3; ++i) if (needConfig[i]) {
                            std::uint8_t who = 0;
                            const bool read = spi.imuWhoAmI(*modules[i], who) == FtdiSpi::Error::Ok;
                            {
                                char text[64];
                                std::snprintf(text, sizeof(text), "WHO_AM_I = 0x%02X%s", unsigned(who), read ? "" : " (blad odczytu SPI)");
                                logImuEvent(i, read && FtdiSpi::imuWhoAmIValid(who), text, who);
                                std::lock_guard<std::mutex> lock(mutex_);
                                imuInfo_[i].whoAmI = who; ++imuInfo_[i].whoAmICount;
                            }
                            if (!read || !FtdiSpi::imuWhoAmIValid(who)) {
                                char text[64];
                                std::snprintf(text, sizeof(text), "IMU nie odpowiada (WHO_AM_I = 0x%02X)", unsigned(who));
                                logFinish(i, false, read ? text : std::string("blad odczytu WHO_AM_I: ") + spi.lastErrorText(), false);
                                break;
                            }
                            configImu = i; configPhase = 0; configReadyAt = now;
                            configAfterZero = everConfigured[i];
                            break;
                        }
                    }
                    if (configImu >= 0 && now >= configReadyAt) {
                        const int i = configImu;
                        unsigned delayMs = 0;
                        if (spi.imuConfigPhase(*modules[i], configPhase, delayMs) != FtdiSpi::Error::Ok) {
                            logFinish(i, false, std::string("blad konfiguracji, faza ") + char('A' + configPhase)
                                + ": " + spi.lastErrorText(), true);
                        } else {
                            logImuEvent(i, true, std::string("konfiguracja: faza ") + char('A' + configPhase)
                                + " OK, nastepna po " + std::to_string(delayMs) + " ms");
                            if (++configPhase < FtdiSpi::imuConfigPhaseCount()) {
                                configReadyAt = Clock::now() + std::chrono::milliseconds(delayMs);
                            } else {
                                everConfigured[i] = true; configDelay[i] = 2s;
                                logFinish(i, true, {}, false);
                            }
                        }
                    }
                }
                control = calibration();
                if (control.recording) {
                    if (!wasRecording) overwrite = control.full;
                    wasRecording = true;
                    bool allValid = true;
                    // A cycle is recorded only when every selected IMU has a good sample (keeps the files in step).
                    for (int i = 0; i < 3; ++i) if (control.selected[i] && (overwrite || data_[i].plot.count < magnetometer::capacity)) allValid &= recordable[i];
                    if (allValid) {
                        bool ok = true;
                        for (int i = 0; i < 3; ++i) if (control.selected[i] && (overwrite || data_[i].plot.count < magnetometer::capacity)) {
                            if (fits_[i]) invalidateFit(i);
                            if (!data_[i].write(overwrite ? control.index : data_[i].plot.count, points[i])) {
                                ok = false; std::lock_guard<std::mutex> lock(mutex_); calibration_.message = data_[i].error; break;
                            }
                        }
                        std::lock_guard<std::mutex> lock(mutex_);
                        for (int i = 0; i < 3; ++i) calibration_.count[i] = data_[i].plot.count;
                        refreshFull();
                        if (ok && overwrite) ++calibration_.index;
                        if (!ok || (overwrite ? calibration_.index == magnetometer::capacity : calibration_.full)) {
                            calibration_.recording = false; calibration_.complete = ok;
                        }
                    }
                }
                if (wasRecording && !calibration().recording) { closeFiles(); wasRecording = false; publishPlots(); }
            } catch (const std::exception& error) {
                motion_.disconnected();
                publish(State::Disconnected, error.what()); closeFiles(); debug.flush();
                if (spi.isOpen()) spi.close();
                wasOnline = wasRecording = false;
                if (wait(1000ms)) break;
            }
            if (spi.timingSink) spi.timingSink("cycle_work", 0, 0, 0, FT_OK,
                std::chrono::duration<double, std::milli>(Clock::now()-diagnosticStart).count());
            next += 33ms;
            if (next < Clock::now()) next = Clock::now();
            if (wait(std::chrono::duration_cast<std::chrono::milliseconds>(next - Clock::now()))) break;
        }
        closeFiles();
        if (spi.isOpen()) {motion_.halt(spi,hardwareState);spi.close();}
        spi.timingSink = {}; motion_.debugSink = {};
        debug.stop(); timing.stop(); espDebug.stop();
        if (debug.failed()) { std::lock_guard<std::mutex> lock(mutex_); calibration_.message = "Blad zapisu imu_debug.csv"; }
        publish(State::Disconnected);
    }

    std::atomic<bool> diagnosticsEnabled_{false};
    MotionControl motion_;
    std::array<bool,2> pendingEspReset_{};
    MotionControl::View motionView_=motion_.view;
    std::optional<RobotState> pendingPose_;
    MotionControl::Mode pendingProcedure_=MotionControl::Mode::Idle;
    bool pendingManualStart_=false, pendingManualNext_=false, pendingManualCancel_=false;
    std::array<std::optional<double>,16> pendingSpeed_{};
    std::array<std::optional<int>,2> pendingTensionPwm_{};
    std::array<std::optional<double>,2> pendingTensionPhaseSeconds_{};
    std::optional<int> pendingTensionCycles_;
    std::array<std::optional<double>,12> pendingHoming_{};
    std::array<std::optional<int>,16> pendingJogPwm_{};
    std::array<double,16> pendingOffset_{};
    int pendingInvert_=-1, pendingJogDirection_=0;
    uint16_t pendingJogAxes_=0;
    std::chrono::steady_clock::time_point jogRequestTime_{};
    std::array<std::optional<magnetometer::AxisAlignedEllipsoid>, 3> fits_{};
    std::array<imu::OrientationFilter, 3> filters_{};
    std::array<imu::MagnetometerMovingAverage, 3> magneticFilters_{};
    std::array<glm::dquat, 3> orientation_{};
    std::array<bool, 3> orientationValid_{};
    std::array<std::string, 3> orientationError_{{"oczekiwanie na odczyt", "oczekiwanie na odczyt", "oczekiwanie na odczyt"}};
    std::array<std::chrono::steady_clock::time_point, 3> orientationTime_{};
    std::array<ImuInfo, 3> imuInfo_{};
    bool fitRequested_ = false;
    std::array<bool, 3> fitSelection_{};
    Calibration calibration_;
    bool clearRequested_ = false;
    std::array<magnetometer::Data, 3> data_;
    std::array<magnetometer::Plot, 3> plots_{};
    std::uint64_t plotsRevision_ = 0;
    std::mutex mutex_;
    std::condition_variable wake_;
    bool stopping_ = false;
    Snapshot status_;
    std::thread worker_;
};
