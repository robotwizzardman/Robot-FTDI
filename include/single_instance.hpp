#pragma once
#include <string>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__linux__)
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#else
#error Unsupported platform for single-instance locking
#endif

// Keep alive until all GUI and hardware workers have stopped.
class SingleInstance {
public:
    enum class Status { Acquired, AlreadyRunning, Error };
    SingleInstance() {
#ifdef _WIN32
        handle_ = CreateMutexW(nullptr, FALSE, L"Local\\RobotFTDI.SingleInstance.v1");
        const DWORD error = GetLastError();
        if (!handle_) error_ = "CreateMutex failed: " + std::to_string(error);
        else status_ = error == ERROR_ALREADY_EXISTS ? Status::AlreadyRunning : Status::Acquired;
#else
        // Stable per-user path, shared by copies launched from different directories.
        // Never unlink: replacing a locked inode could allow two owners.
        const std::string path = "/tmp/robot-ftdi-" + std::to_string(getuid()) + ".lock";
        fd_ = open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
        if (fd_ < 0) { error_ = std::strerror(errno); return; }
        struct stat info {};
        if (fstat(fd_, &info) != 0 || !S_ISREG(info.st_mode) || info.st_uid != getuid()) {
            error_ = "Invalid lock file: " + path; return;
        }
        if (flock(fd_, LOCK_EX | LOCK_NB) == 0) status_ = Status::Acquired;
        else if (errno == EWOULDBLOCK || errno == EAGAIN) status_ = Status::AlreadyRunning;
        else error_ = std::strerror(errno);
#endif
    }
    ~SingleInstance() {
#ifdef _WIN32
        if (handle_) CloseHandle(handle_);
#else
        if (fd_ >= 0) close(fd_);
#endif
    }
    SingleInstance(const SingleInstance&) = delete;
    SingleInstance& operator=(const SingleInstance&) = delete;
    Status status() const { return status_; }
    const std::string& error() const { return error_; }
private:
    Status status_ = Status::Error;
    std::string error_;
#ifdef _WIN32
    HANDLE handle_ = nullptr;
#else
    int fd_ = -1;
#endif
};
