build:
    cmake -S . -B build -G Ninja && cmake --build build

# arm64 binary for the robot, built here with the pixi cross-compiler (cmake/aarch64-linux-gnu.cmake).
build-arm64:
    pixi run env -u CFLAGS -u CXXFLAGS -u CPPFLAGS -u LDFLAGS \
        cmake -S . -B build-arm64 -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/aarch64-linux-gnu.cmake -DALIENGO_WITH_SDK=ON
    pixi run cmake --build build-arm64
    pixi run ctest --test-dir build-arm64 --output-on-failure

# config/ only overwrites files that are older on the robot, so config saved there (w in the TUI) is kept.
# The robot's rsync (Ubuntu 18.04) predates --mkpath, hence the mkdir.
# Build for arm64 and rsync the binary, the SDK library next to it, and config/ to host:dir.
deploy host="aliengo" dir="aliengo_excitation": build-arm64
    ssh {{host}} mkdir -p {{dir}}/config
    rsync -avz build-arm64/aliengo_excitation build-arm64/libunitree_legged_sdk.so {{host}}:{{dir}}/
    rsync -avz --update config/ {{host}}:{{dir}}/config/
    @echo "run: ssh -t {{host}} 'cd {{dir}} && sudo ./aliengo_excitation'"

fmt:
    clang-format -i src/*.cpp include/*.h tests/*.cpp

