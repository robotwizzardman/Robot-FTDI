CC := gcc
CXX := g++

# ============================================================
# Third party
# ============================================================

IMGUI_ROOT := imgui-master
GLFW_ROOT := glfw-master
OPENCV_ROOT := opencv-5.x

THIRD_PARTY_BUILD := build/third_party

GLFW_BUILD_DIR := $(THIRD_PARTY_BUILD)/glfw
GLFW_INSTALL_DIR := $(THIRD_PARTY_BUILD)/glfw-install
GLFW_STAMP := $(GLFW_INSTALL_DIR)/.built

OPENCV_BUILD_DIR := $(THIRD_PARTY_BUILD)/opencv
OPENCV_INSTALL_DIR := $(THIRD_PARTY_BUILD)/opencv-install
OPENCV_STAMP := $(OPENCV_INSTALL_DIR)/.built

# Parallel jobs for the GLFW and OpenCV builds. Without a limit CMake runs
# unlimited jobs, which can exhaust RAM (OpenCV). Override: make JOBS=4
JOBS ?= 2


# ============================================================
# OS detection
# ============================================================

ifeq ($(OS),Windows_NT)

OS_NAME := Windows

else

OS_NAME := $(shell uname -s)

ifneq ($(filter MINGW% MSYS% CYGWIN%,$(OS_NAME)),)
OS_NAME := Windows
endif

endif


# ============================================================
# Windows
# ============================================================

ifeq ($(OS_NAME),Windows)

# ------------------------------------------------------------
# FTDI
# ------------------------------------------------------------

LIBMPSSE_ROOT := libmpsse_windows
LIBFTD2XX_ROOT := libftd2xx-windows-x86_64/amd64
LIB_BUILD_DIR := libmpsse_windows/build/x64/DLL

INCLUDES := \
	-Iinclude \
	-I$(LIBMPSSE_ROOT)/include \
	-Ilibftd2xx-windows-x86_64 \
	-Iglm

LDFLAGS := \
	-mwindows \
	-L$(LIB_BUILD_DIR) \
	-L$(LIBFTD2XX_ROOT)

LDLIBS := \
	-lmpsse \
	-l:ftd2xx.lib


# ------------------------------------------------------------
# CMake
# ------------------------------------------------------------

CMAKE_GENERATOR := \
	-G "MinGW Makefiles" \
	-DCMAKE_MAKE_PROGRAM=$(MAKE)


# ------------------------------------------------------------
# GLFW
# ------------------------------------------------------------

GLFW_CMAKE_OPTIONS := \
	-DGLFW_BUILD_WIN32=ON


# ------------------------------------------------------------
# OpenCV
# ------------------------------------------------------------

OPENCV_PLATFORM_OPTIONS :=

# OpenCV MinGW installs libraries here
OPENCV_LIB_DIR := $(OPENCV_INSTALL_DIR)/x64/mingw/lib
OPENCV_BIN_DIR := $(OPENCV_INSTALL_DIR)/x64/mingw/bin


# ------------------------------------------------------------
# Windows libraries
# ------------------------------------------------------------

GUI_SYSTEM_LIBS := \
	-lopengl32 \
	-lgdi32 \
	-luser32 \
	-lshell32 \
	-lole32 \
	-lstrmiids \
	-luuid \
	-lwinmm


TARGET := robot_ftdi.exe


# ============================================================
# Linux
# ============================================================

else

# ------------------------------------------------------------
# FTDI
# ------------------------------------------------------------

LIBMPSSE_ROOT := libmpsse_linux
LIBFTD2XX_ROOT := libftd2xx-linux-x86_64
LIB_BUILD_DIR := libmpsse_linux/build

INCLUDES := \
	-Iinclude \
	-I$(LIBMPSSE_ROOT)/include \
	-I$(LIBFTD2XX_ROOT) \
	-Iglm

LDFLAGS := \
	-L$(LIB_BUILD_DIR) \
	-L$(LIBFTD2XX_ROOT) \
	-Wl,-rpath,'$$ORIGIN/$(LIB_BUILD_DIR)' \
	-Wl,-rpath,'$$ORIGIN/$(LIBFTD2XX_ROOT)'

LDLIBS := \
	-lmpsse \
	-lftd2xx


# ------------------------------------------------------------
# CMake
# ------------------------------------------------------------

CMAKE_GENERATOR :=


# ------------------------------------------------------------
# GLFW
# ------------------------------------------------------------

GLFW_CMAKE_OPTIONS := \
	-DGLFW_BUILD_X11=ON \
	-DGLFW_BUILD_WAYLAND=OFF


# ------------------------------------------------------------
# OpenCV
# ------------------------------------------------------------

# OpenCV from the system (package libopencv-dev), found with pkg-config.
# The bundled opencv-5.x is built only on Windows: on Linux its build failed
# to link (bundled libjpeg-turbo). The application needs core, imgproc,
# imgcodecs and videoio, all present in the system OpenCV 4.
OPENCV_FROM_SYSTEM := 1
OPENCV_STAMP :=
OPENCV_CFLAGS := $(shell pkg-config --cflags opencv4)
OPENCV_SYSTEM_LIBS := $(shell pkg-config --libs-only-L opencv4) \
	-lopencv_videoio -lopencv_imgcodecs -lopencv_imgproc -lopencv_core


# ------------------------------------------------------------
# Linux libraries
# ------------------------------------------------------------

GUI_SYSTEM_LIBS := \
	-lGL \
	-lX11 \
	-lXrandr \
	-lXi \
	-lXcursor \
	-lXinerama \
	-lXext \
	-ldl \
	-pthread \
	-lrt \
	-lm


TARGET := robot_ftdi

endif


# ============================================================
# Include paths
# ============================================================

INCLUDES += \
	-I$(IMGUI_ROOT) \
	-I$(IMGUI_ROOT)/backends \
	-I$(GLFW_INSTALL_DIR)/include

ifeq ($(OPENCV_FROM_SYSTEM),1)
INCLUDES += $(OPENCV_CFLAGS)
else
INCLUDES += \
	-I$(OPENCV_INSTALL_DIR)/include \
	-I$(OPENCV_INSTALL_DIR)/include/opencv4
endif


# ============================================================
# Compiler flags
# ============================================================

# -MMD -MP: the compiler writes build/*.d with the headers each object uses,
# so a change in include/*.hpp rebuilds the objects that include it.
CFLAGS := \
	-Wall \
	-Wextra \
	-MMD \
	-MP \
	$(INCLUDES)

CXXFLAGS := \
	$(CFLAGS) \
	-std=c++17


# ============================================================
# Project sources
# ============================================================

SRC_C := $(wildcard src/*.c)
SRC_CPP := $(wildcard src/*.cpp)

OBJ_C := \
	$(patsubst src/%.c,build/%.o,$(SRC_C))

OBJ_CPP := \
	$(patsubst src/%.cpp,build/%.o,$(SRC_CPP))


# ============================================================
# Dear ImGui
# ============================================================

IMGUI_SRC_CPP := \
	$(IMGUI_ROOT)/imgui.cpp \
	$(IMGUI_ROOT)/imgui_draw.cpp \
	$(IMGUI_ROOT)/imgui_tables.cpp \
	$(IMGUI_ROOT)/imgui_widgets.cpp \
	$(IMGUI_ROOT)/backends/imgui_impl_glfw.cpp \
	$(IMGUI_ROOT)/backends/imgui_impl_opengl3.cpp

IMGUI_OBJ := \
	$(patsubst $(IMGUI_ROOT)/%.cpp,build/imgui/%.o,$(IMGUI_SRC_CPP))


# ============================================================
# All objects
# ============================================================

OBJ := \
	$(OBJ_C) \
	$(OBJ_CPP) \
	$(IMGUI_OBJ)

# Header dependencies written by -MMD (missing before the first build).
# They contain rules, so the default goal is set explicitly.
.DEFAULT_GOAL := all
-include $(OBJ:.o=.d)


# ============================================================
# GLFW library
# ============================================================

GLFW_LIB = $(firstword \
	$(wildcard $(GLFW_INSTALL_DIR)/lib/libglfw3.a) \
	$(wildcard $(GLFW_INSTALL_DIR)/lib64/libglfw3.a))


# ============================================================
# OpenCV libraries
# ============================================================

ifeq ($(OS_NAME),Windows)

OPENCV_CORE_LIB = $(firstword \
	$(wildcard $(OPENCV_LIB_DIR)/libopencv_core*.dll.a))

OPENCV_IMGPROC_LIB = $(firstword \
	$(wildcard $(OPENCV_LIB_DIR)/libopencv_imgproc*.dll.a))

OPENCV_IMGCODECS_LIB = $(firstword \
	$(wildcard $(OPENCV_LIB_DIR)/libopencv_imgcodecs*.dll.a))

OPENCV_VIDEOIO_LIB = $(firstword \
	$(wildcard $(OPENCV_LIB_DIR)/libopencv_videoio*.dll.a))

OPENCV_DLLS = \
	$(wildcard $(OPENCV_BIN_DIR)/*.dll)

else

OPENCV_CORE_LIB = $(firstword \
	$(wildcard $(OPENCV_LIB_DIR)/libopencv_core.so))

OPENCV_IMGPROC_LIB = $(firstword \
	$(wildcard $(OPENCV_LIB_DIR)/libopencv_imgproc.so))

OPENCV_IMGCODECS_LIB = $(firstword \
	$(wildcard $(OPENCV_LIB_DIR)/libopencv_imgcodecs.so))

OPENCV_VIDEOIO_LIB = $(firstword \
	$(wildcard $(OPENCV_LIB_DIR)/libopencv_videoio.so))

endif


OPENCV_LIBS = \
	$(OPENCV_VIDEOIO_LIB) \
	$(OPENCV_IMGCODECS_LIB) \
	$(OPENCV_IMGPROC_LIB) \
	$(OPENCV_CORE_LIB)

ifeq ($(OPENCV_FROM_SYSTEM),1)
OPENCV_LIBS = $(OPENCV_SYSTEM_LIBS)
endif


# ============================================================
# Main targets
# ============================================================

.PHONY: all clean

all: $(TARGET)


# ============================================================
# Final linking
# ============================================================

$(TARGET): Makefile $(GLFW_STAMP) $(OPENCV_STAMP) $(OBJ)
	@cmake -E echo "========================================"
	@cmake -E echo "Linking $(TARGET)"
	@cmake -E echo "========================================"

	$(CXX) \
		$(OBJ) \
		$(LDFLAGS) \
		$(GLFW_LIB) \
		$(OPENCV_LIBS) \
		$(LDLIBS) \
		$(GUI_SYSTEM_LIBS) \
		-o $@

ifeq ($(OS_NAME),Windows)

	@cmake -E echo "Copying OpenCV runtime DLLs"

	$(if $(strip $(OPENCV_DLLS)), \
		cmake -E copy_if_different $(OPENCV_DLLS) ., \
		cmake -E echo "No OpenCV runtime DLLs found")

endif


# ============================================================
# Project C files
# ============================================================

build/%.o: src/%.c | build
	$(CC) $(CFLAGS) -c $< -o $@


# ============================================================
# Project C++ files
# ============================================================

build/%.o: src/%.cpp | build $(GLFW_STAMP) $(OPENCV_STAMP)
	$(CXX) $(CXXFLAGS) -c $< -o $@


# ============================================================
# Dear ImGui objects
# ============================================================

build/imgui/%.o: $(IMGUI_ROOT)/%.cpp | build $(GLFW_STAMP)
	@cmake -E make_directory "$(dir $@)"
	$(CXX) $(CXXFLAGS) -c $< -o $@


# ============================================================
# GLFW
# ============================================================

$(GLFW_STAMP):

	@cmake -E echo "========================================"
	@cmake -E echo "Building GLFW"
	@cmake -E echo "========================================"

	@cmake -E make_directory "$(GLFW_BUILD_DIR)"
	@cmake -E make_directory "$(GLFW_INSTALL_DIR)"

	cmake \
		-S "$(GLFW_ROOT)" \
		-B "$(GLFW_BUILD_DIR)" \
		$(CMAKE_GENERATOR) \
		-DCMAKE_BUILD_TYPE=Release \
		-DCMAKE_C_COMPILER=$(CC) \
		-DCMAKE_CXX_COMPILER=$(CXX) \
		-DCMAKE_INSTALL_PREFIX="$(abspath $(GLFW_INSTALL_DIR))" \
		-DBUILD_SHARED_LIBS=OFF \
		-DGLFW_BUILD_EXAMPLES=OFF \
		-DGLFW_BUILD_TESTS=OFF \
		-DGLFW_BUILD_DOCS=OFF \
		-DGLFW_INSTALL=ON \
		$(GLFW_CMAKE_OPTIONS)

	cmake \
		--build "$(GLFW_BUILD_DIR)" \
		--config Release \
		--parallel $(JOBS)

	cmake \
		--install "$(GLFW_BUILD_DIR)" \
		--config Release

	@cmake -E touch "$(GLFW_STAMP)"


# ============================================================
# OpenCV
# ============================================================

# Bundled OpenCV build (Windows). On Linux the system OpenCV is used instead.
ifneq ($(OPENCV_FROM_SYSTEM),1)
$(OPENCV_STAMP):

	@cmake -E echo "========================================"
	@cmake -E echo "Building OpenCV"
	@cmake -E echo "========================================"

	@cmake -E make_directory "$(OPENCV_BUILD_DIR)"
	@cmake -E make_directory "$(OPENCV_INSTALL_DIR)"

	cmake \
		-S "$(OPENCV_ROOT)" \
		-B "$(OPENCV_BUILD_DIR)" \
		$(CMAKE_GENERATOR) \
		-DCMAKE_BUILD_TYPE=Release \
		-DCMAKE_C_COMPILER=$(CC) \
		-DCMAKE_CXX_COMPILER=$(CXX) \
		-DCMAKE_INSTALL_PREFIX="$(abspath $(OPENCV_INSTALL_DIR))" \
		-DCMAKE_INSTALL_LIBDIR=lib \
		-DBUILD_SHARED_LIBS=ON \
		-DBUILD_LIST=core,imgproc,imgcodecs,videoio \
		-DBUILD_TESTS=OFF \
		-DBUILD_PERF_TESTS=OFF \
		-DBUILD_EXAMPLES=OFF \
		-DBUILD_opencv_apps=OFF \
		-DBUILD_JAVA=OFF \
		-DBUILD_opencv_python3=OFF \
		-DWITH_QT=OFF \
		-DWITH_GTK=OFF \
		-DWITH_OPENGL=OFF \
		-DWITH_FFMPEG=OFF \
		-DWITH_GSTREAMER=OFF \
		-DWITH_IPP=OFF \
		-DWITH_OPENCL=OFF \
		$(OPENCV_PLATFORM_OPTIONS)

	cmake \
		--build "$(OPENCV_BUILD_DIR)" \
		--config Release \
		--parallel $(JOBS)

	cmake \
		--install "$(OPENCV_BUILD_DIR)" \
		--config Release

	@cmake -E touch "$(OPENCV_STAMP)"
endif


# ============================================================
# Build directory
# ============================================================

build:
	@cmake -E make_directory build


# ============================================================
# Clean
# ============================================================

clean:
	@cmake -E rm -rf build
	@cmake -E rm -f robot_ftdi
	@cmake -E rm -f robot_ftdi.exe


# ============================================================
# Linux: regula udev dla FT232H (jednorazowo, wymaga sudo)
# ============================================================

.PHONY: udev

udev:
	sudo install -m 644 tools/linux/99-robot-ft232h.rules /etc/udev/rules.d/99-robot-ft232h.rules
	sudo udevadm control --reload-rules
	@echo "Regula zainstalowana. Odlacz i podlacz FT232H."

#stary makefile, zostawiam na wszelki wypadek

# CC := gcc
# CXX := g++

# # ================================
# # OS detection
# # ================================
# OS_NAME := $(shell uname -s 2>/dev/null || echo Windows)
# ifeq ($(OS),Windows_NT)
# OS_NAME := Windows
# endif
# ifeq ($(findstring MINGW,$(OS_NAME)),MINGW)
# OS_NAME := Windows
# endif
# ifeq ($(findstring MSYS,$(OS_NAME)),MSYS)
# OS_NAME := Windows
# endif
# ifeq ($(findstring CYGWIN,$(OS_NAME)),CYGWIN)
# OS_NAME := Windows
# endif

# # ================================
# # Paths per OS
# # ================================
# ifeq ($(OS_NAME),Windows)
# LIBMPSSE_ROOT := libmpsse_windows
# LIBFTD2XX_ROOT := libftd2xx-windows-x86_64/amd64
# LIB_BUILD_DIR := libmpsse_windows/build/x64/DLL

# INCLUDES := -Iinclude -I$(LIBMPSSE_ROOT)/include -Ilibftd2xx-windows-x86_64 -Iglm

# LDFLAGS := -L$(LIB_BUILD_DIR) -L$(LIBFTD2XX_ROOT)

# LDLIBS := -lmpsse -l:ftd2xx.lib

# else
# LIBMPSSE_ROOT := libmpsse_linux
# LIBFTD2XX_ROOT := libftd2xx-linux-x86_64
# LIB_BUILD_DIR := libmpsse_linux/build

# INCLUDES := -Iinclude -I$(LIBMPSSE_ROOT)/include -I$(LIBFTD2XX_ROOT) -Iglm

# LDFLAGS := -L$(LIB_BUILD_DIR) -L$(LIBFTD2XX_ROOT) \
#            -Wl,-rpath,'$$ORIGIN/$(LIB_BUILD_DIR)'

# LDLIBS := -lmpsse -lftd2xx
# endif

# # ================================
# # Flags
# # ================================
# CFLAGS := -Wall -Wextra $(INCLUDES)
# CXXFLAGS := $(CFLAGS) -std=c++17

# # ================================
# # Sources
# # ================================
# SRC_C := $(wildcard src/*.c)
# SRC_CPP := $(wildcard src/*.cpp)

# OBJ_C := $(patsubst src/%.c, build/%.o, $(SRC_C))
# OBJ_CPP := $(patsubst src/%.cpp, build/%.o, $(SRC_CPP))

# OBJ := $(OBJ_C) $(OBJ_CPP)

# TARGET := robot_ftdi

# # ================================
# # Targets
# # ================================
# .PHONY: all clean

# all: $(TARGET)

# $(TARGET): $(OBJ)
# 	$(CXX) $(OBJ) $(LDFLAGS) $(LDLIBS) -o $@

# build/%.o: src/%.c | build
# 	$(CC) $(CFLAGS) -c $< -o $@

# build/%.o: src/%.cpp | build
# 	$(CXX) $(CXXFLAGS) -c $< -o $@

# build:
# 	@mkdir -p build

# clean:
# 	rm -rf build $(TARGET)
