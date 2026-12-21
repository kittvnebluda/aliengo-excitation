# Cross-compile for the robot's arm64 onboard PC with the pixi toolchain (pixi.toml): `just build-arm64`.
#
# The sysroot holds glibc 2.17, so the binary asks for no newer glibc than that. libstdc++ and libgcc are linked in
# statically: the robot's own libstdc++ (GCC 7 on Ubuntu 18.04) is too old for C++20.
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

if(NOT DEFINED ENV{CONDA_PREFIX})
  message(FATAL_ERROR "run inside the pixi environment: pixi run cmake ... (or `just build-arm64`)")
endif()
set(_prefix $ENV{CONDA_PREFIX})
set(_triple aarch64-conda-linux-gnu)

set(CMAKE_C_COMPILER ${_prefix}/bin/${_triple}-gcc)
set(CMAKE_CXX_COMPILER ${_prefix}/bin/${_triple}-g++)
set(CMAKE_SYSROOT ${_prefix}/${_triple}/sysroot)

# Look for libraries and headers in the sysroot only, never on the host; programs come from the host.
set(CMAKE_FIND_ROOT_PATH ${CMAKE_SYSROOT})
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

set(CMAKE_EXE_LINKER_FLAGS_INIT "-static-libstdc++ -static-libgcc")
# glibc 2.17 keeps dladdr (used by the static libstdc++'s time zone code) in libdl.
set(CMAKE_CXX_STANDARD_LIBRARIES_INIT "-ldl")

# Lets ctest run the arm64 tests on this machine through qemu user-mode emulation.
find_program(_qemu NAMES qemu-aarch64-static qemu-aarch64)
if(_qemu)
  set(CMAKE_CROSSCOMPILING_EMULATOR ${_qemu} -L ${CMAKE_SYSROOT})
endif()
