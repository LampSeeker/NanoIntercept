# AeroKit Integration Guide

AeroKit is the zero-heap, exception-free C++20 GNC SDK extracted from `NanoIntercept`.
Public headers live exclusively under `include/aerokit/` (`core`, `tracking`, `estimation`, `guidance`, `comm`); internal implementations are encapsulated behind fixed-size aligned static storage (no `std::unique_ptr`, no heap allocation).

| Target | Header | Purpose |
| :--- | :--- | :--- |
| `AeroKit::Core` | `<aerokit/core/types.hpp>` | `Real`, Eigen vector/matrix aliases, `GuidanceMode`, `Detection2DCore` |
| `AeroKit::Tracking` | `<aerokit/tracking/ocsort.hpp>` | `OCSORTCore` (16×16×8 static pool, ORU, OCM, optional GMC affine) |
| `AeroKit::Estimation` | `<aerokit/estimation/inekf.hpp>` | `TargetInEKFCore` (right-invariant `SE₂(3)` InEKF, shutter-IMU delay compensation) |
| `AeroKit::Guidance` | `<aerokit/guidance/ogl_singer_fov.hpp>` | `GuidanceController3DCore` (`VectorPNG`, `TPNG`, `OglSingerFov`, `OglSingerFovRL`, ZEM) |
| `AeroKit::Comm` | `<aerokit/comm/uart_parser.hpp>` | `VisionUartParser` + `CRC16-CCITT` wire protocol |

---

## 1. Standalone C++20 App (`cmake --install` + `find_package`)

### Install AeroKit

```bash
cmake -S . -B build/sdk -DCMAKE_BUILD_TYPE=Release -DAEROKIT_PROFILE=DESKTOP -DAEROKIT_BUILD_TESTS=OFF
cmake --build build/sdk --config Release
cmake --install build/sdk --config Release --prefix /path/to/aerokit-install
```

Add `-DAEROKIT_PROFILE=EMBEDDED` for `-fno-exceptions -fno-rtti -Wall -Wextra -Wpedantic -Werror` and `EIGEN_RUNTIME_NO_MALLOC`, or `-DAEROKIT_REAL_DOUBLE=ON` to switch `AeroKit::Core::Real` from `float` to `double`.

### Consume via `CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.20)
project(MyGncApp LANGUAGES CXX)

find_package(AeroKit REQUIRED)

add_executable(my_gnc_app main.cpp)
target_link_libraries(my_gnc_app PRIVATE
    AeroKit::Core
    AeroKit::Tracking
    AeroKit::Estimation
    AeroKit::Guidance
    AeroKit::Comm
)
```

Configure with `-DAeroKit_DIR=/path/to/aerokit-install/lib/cmake/AeroKit` (or `-DCMAKE_PREFIX_PATH=/path/to/aerokit-install`).

```cpp
#include <aerokit/guidance/ogl_singer_fov.hpp>

int main() {
    AeroKit::Guidance::GuidanceController3DCore ctrl;
    AeroKit::Guidance::PursuitResult out{};
    const auto status = ctrl.compute_pursuit_accel(
        AeroKit::Core::Vec3r::Zero(),
        AeroKit::Core::Vec3r(10.0f, 0.0f, 0.0f),
        AeroKit::Core::Vec3r(40.0f, 4.0f, 1.0f),
        AeroKit::Core::Vec3r(-2.0f, 1.0f, 0.0f),
        nullptr,
        AeroKit::Guidance::GuidanceMode::OglSingerFov,
        out
    );
    return status == AeroKit::Guidance::GuidanceStatus::Ok ? 0 : 1;
}
```

---

## 2. Unreal Engine 5 (`ThirdParty` Module Integration)

1. Run `cmake --install` (Windows Release, default `float32`) to produce `include/aerokit/` and `lib/aerokit_*.lib`.
2. Copy the install prefix into `Plugins/AeroKit/Source/ThirdParty/AeroKit/` (plus Eigen3 headers under `ThirdParty/Eigen3/include/`).
3. Reference the static archives and headers inside your `Build.cs`:

```csharp
using System.IO;
using UnrealBuildTool;

public class AeroKitBridge : ModuleRules
{
    public AeroKitBridge(ReadOnlyTargetRules Target) : base(Target)
    {
        PublicIncludePaths.Add(Path.Combine(ModuleDirectory, "../ThirdParty/AeroKit/include"));
        PublicIncludePaths.Add(Path.Combine(ModuleDirectory, "../ThirdParty/Eigen3/include"));
        PublicAdditionalLibraries.AddRange(new string[]
        {
            Path.Combine(ModuleDirectory, "../ThirdParty/AeroKit/lib/aerokit_Tracking.lib"),
            Path.Combine(ModuleDirectory, "../ThirdParty/AeroKit/lib/aerokit_Estimation.lib"),
            Path.Combine(ModuleDirectory, "../ThirdParty/AeroKit/lib/aerokit_Guidance.lib"),
            Path.Combine(ModuleDirectory, "../ThirdParty/AeroKit/lib/aerokit_Comm.lib"),
        });
    }
}
```

**Coordinate & unit conversion (UE5 ↔ AeroKit):**
- AeroKit uses **meters**, **m/s**, **m/s²**, and a **right-handed** frame (`float32` by default).
- Unreal Engine 5 uses **centimeters** and a **left-handed Z-up** frame (`X` forward, `Y` right, `Z` up).
- Convert positions/velocities at the bridge boundary: `AeroKit::Core::Vec3r(v.X * 0.01f, -v.Y * 0.01f, v.Z * 0.01f)` and flip `Y` back with `* 100.0f` for accelerations.
- Keep `OCSORTCore` (~48 KB) as a member of a subsystem or actor component allocated once; never construct it on the game-thread stack every tick.

---

## 3. Python (`import aerokit` + 6-DoF Simulator)

Windows (from VS Developer Command Prompt with `eigen3:x64-windows` in `vcpkg`):

```powershell
.\.venv\Scripts\python.exe -m pip install nanobind scikit-build-core pytest
.\.venv\Scripts\python.exe -m pip install --no-build-isolation -e .
.\.venv\Scripts\python.exe -m pytest tests/test_python_bindings.py -v
```

Run the 6-DoF visual simulator with the C++20 core backend:

```powershell
.\.venv\Scripts\python.exe run_6dof_visual_sim.py --scenario all --backend cpp --no-video
```

- Default `--backend python` never imports `aerokit`, keeping pure-Python environments working.
- Pure GNC core benchmark (`use_gmc=False`, 2,000 steps): `292.6 µs/step` (Python) vs **`34.0 µs/step`** (`aerokit` C++20, **`8.61×` speedup**).

---

## 4. ESP-IDF (`XIAO ESP32-S3`)

```bash
bash firmware/xiao_esp32s3/build.sh --test
```

`build.sh` copies `include/aerokit/` and `src/cpp/core/*.{hpp,cpp}` into an isolated WSL build directory without spaces and compiles with `-fno-exceptions -fno-rtti`, `float32`, and zero heap allocation (`0` dynamic allocation symbols verified with `nm -u`).
