[![Ask DeepWiki](https://deepwiki.com/badge.svg)](https://deepwiki.com/DroneEngage/droneengage_mavlink)

[![Ardupilot Cloud EcoSystem](https://cloud.ardupilot.org/_static/ardupilot_logo.png "Ardupilot Cloud EcoSystem")](https://cloud.ardupilot.org "Ardupilot Cloud EcoSystem") **Drone Engage** is part of Ardupilot Cloud Eco System

------------

![Drone Engage Mavlink Module](resources/de_logo_title.png) 

#Drone Engage Mavlink Module

# What is Drone-Mavlink ?

Drone Mavlink is the most important [Drone-Engage](https://cloud.ardupilot.org "Drone-Engage") plugin.

[Raspberry-pi boards to run Drone-Engage](https://cloud.ardupilot.org/_images/setup1.png "Raspberry-pi boards to run Drone-Engage")


[![https://cloud.ardupilot.org/_images/setup1.png](https://cloud.ardupilot.org/_images/setup1.png "https://cloud.ardupilot.org/_images/setup1.png")](https://cloud.ardupilot.org/_images/setup1.png "https://cloud.ardupilot.org/_images/setup1.png")

------------

# Build Instructions

## Simple Build (Quick Start)

For a quick build with default settings:

```bash
# Clone the repository
git clone https://github.com/DroneEngage/droneengage_mavlink.git
cd droneengage_mavlink

# Build using the provided script
./build.sh

# The executables will be created in bin/de_ardupilot and bin/de_betaflight
```

## Advanced Build Options

### Manual Build with Custom Configuration

```bash
# Clone the repository
git clone https://github.com/DroneEngage/droneengage_mavlink.git
cd droneengage_mavlink

# Create build directory
mkdir build && cd build

# Configure with CMake (Debug build - default)
cmake ..

# Or configure for Release build
cmake -DCMAKE_BUILD_TYPE=RELEASE ..

# Build the project
make -j$(nproc)

# Generate packages (optional)
cpack
```

### Build Options

- **Debug Build**: Includes debugging symbols, optimized for development
- **Release Build**: Optimized for production, includes version increment
- **DE_BETAFLIGHT_BUILD**: Builds the `de_betaflight` production executable. It is ON by default; use `-DDE_BETAFLIGHT_BUILD=OFF` for an ArduPilot/PX4-only build.
- **DE_SIM_BUILD**: Also builds `de_mavlink_sim`. This option is independent of the flight-controller family. There is no `de_betaflight_sim`; the same `de_betaflight` binary uses UART or TCP connection settings for hardware and SITL.

Build one flight-controller target or both production targets together:

```bash
mkdir build && cd build
cmake -DCMAKE_EXPORT_COMPILE_COMMANDS=ON ..

# one target
make de_ardupilot
make de_betaflight

# both production targets and every enabled optional target
make -j$(nproc)
```

Run the test families separately:

```bash
# controller-independent tests
make -C src/test test-common

# ArduPilot/PX4-family tests
make -C src/test test-ardupilot

# Betaflight-family tests plus the cross-family build-input inspection
make -C src/test test-betaflight
```

`test-betaflight` reads `../../build/compile_commands.json` by default. Pass `BUILD_DIR=<path-to-build>` when the CMake build directory has another name.

### Package Generation

The build system can generate multiple package formats:

```bash
cd build

# Generate all package types (.deb, .tar.gz, .sh)
cpack

# Generate specific package type
cpack -G DEB        # Debian package
cpack -G TGZ        # Tar.gz archive  
cpack -G STGZ       # Self-extracting shell script
```

### Package Contents

Generated packages install to:
- `/home/$USER/drone_engage/de_mavlink/de_ardupilot` - ArduPilot/PX4 executable
- `/home/$USER/drone_engage/de_mavlink/de_betaflight` - Betaflight executable when `DE_BETAFLIGHT_BUILD` is ON
- `/home/$USER/drone_engage/de_mavlink/de_mavlink.config.module.json` - Configuration file
- `/home/$USER/drone_engage/de_mavlink/template.json` - Template file

### Installing .deb Package

```bash
sudo dpkg -i build/packages/de-mavlink-plugin-*.deb
```

### Build Dependencies

- GCC/G++ compiler
- CMake 3.1+
- pthreads library
- libstdc++6

### Version Management

The project uses automatic version management:
- Major.Minor.Bugfix.Build format
- Build number auto-increments on RELEASE builds

## Android Build (DE_ANDROID)

The same sources build as `libde_mavlink.so` for Android (NDK), exporting
`de_module_main` / `de_module_request_stop` for a host process to dlopen.
The Linux executable build is unchanged.

Prerequisites: Android NDK (see the app's `deNative/third_party` output —
run `build_deps.sh` there first for the pinned OpenSSL).

```bash
NDK=<sdk>/ndk/26.3.11579264
cmake -S . -B build-android-arm64 \
  -DCMAKE_TOOLCHAIN_FILE=$NDK/build/cmake/android.toolchain.cmake \
  -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=24 \
  -DANDROID_STL=c++_shared -DDE_ANDROID=ON \
  -DDE_THIRDPARTY_DIR=<deNative>/third_party/out/arm64-v8a
cmake --build build-android-arm64   # produces libde_mavlink.so
```

Use `-DANDROID_ABI=x86_64` with `out/x86_64` for the emulator ABI.
- Version defined in CMakeLists.txt (MAJOR_VERSION, MINOR_VERSION, BUGFIX_VERSION)

------------

[![Ardupilot Cloud EcoSystem](https://cloud.ardupilot.org/_static/ardupilot_logo.png "Ardupilot Cloud EcoSystem")](https://cloud.ardupilot.org "Ardupilot Cloud EcoSystem") **Drone Engage** is part of Ardupilot Cloud Eco System

