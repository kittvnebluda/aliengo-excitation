cmake_minimum_required(VERSION 3.24)
project(aliengo_excitation LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(ALIENGO_WITH_SDK "Build the unitree_legged_sdk backend (needs liblcm at run time)" ON)
option(ALIENGO_BUILD_TESTS "Build the unit tests" ON)
set(UNITREE_SDK_DIR "$ENV{HOME}/Projects/unitree_legged_sdk" CACHE PATH "unitree_legged_sdk checkout")

include(FetchContent)
FetchContent_Declare(ftxui GIT_REPOSITORY https://github.com/ArthurSonzogni/FTXUI GIT_TAG v7.0.3 GIT_SHALLOW TRUE)
FetchContent_Declare(tomlplusplus GIT_REPOSITORY https://github.com/marzer/tomlplusplus GIT_TAG v3.5.1 GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(ftxui tomlplusplus)

# Everything but the SDK backend and the TUI, so the tests build without either.
add_library(excitation_core STATIC
  src/config.cpp
  src/controller.cpp
  src/excitation.cpp
  src/fake_robot.cpp
  src/recorder.cpp
  src/session.cpp
)
target_include_directories(excitation_core PUBLIC include)
find_package(Threads REQUIRED)
target_link_libraries(excitation_core PUBLIC tomlplusplus::tomlplusplus Threads::Threads)
target_compile_options(excitation_core PRIVATE -Wall -Wextra)

add_executable(aliengo_excitation src/main.cpp src/hotkeys.cpp src/tui.cpp)
target_link_libraries(aliengo_excitation PRIVATE excitation_core ftxui::component ftxui::dom ftxui::screen)
target_compile_options(aliengo_excitation PRIVATE -Wall -Wextra)

if(ALIENGO_WITH_SDK)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
    set(UNITREE_ARCH arm64)
  else()
    set(UNITREE_ARCH amd64)
  endif()
  set(UNITREE_SDK_LIB ${UNITREE_SDK_DIR}/lib/cpp/${UNITREE_ARCH}/libunitree_legged_sdk.so)
  target_sources(aliengo_excitation PRIVATE src/unitree_robot.cpp)
  target_compile_definitions(aliengo_excitation PRIVATE ALIENGO_WITH_SDK BOOST_BIND_GLOBAL_PLACEHOLDERS)
  # The SDK headers trigger warnings of their own; keep them out of ours.
  target_include_directories(aliengo_excitation SYSTEM PRIVATE ${UNITREE_SDK_DIR}/include)
  target_link_libraries(aliengo_excitation PRIVATE ${UNITREE_SDK_LIB})

  if(CMAKE_CROSSCOMPILING)
    # The SDK headers include <lcm/...> and <boost/...>; our code only needs them as headers (it calls no lcm or
    # boost library function), so take them from the host. Link them into a directory of their own: putting the
    # host's /usr/include on the path would also pull in the host's libc headers.
    set(ALIENGO_HOST_INCLUDE_DIR /usr/include CACHE PATH "Host directory holding the lcm/ and boost/ headers")
    set(sdk_deps ${CMAKE_BINARY_DIR}/sdk-deps)
    foreach(dep lcm boost)
      if(NOT EXISTS ${ALIENGO_HOST_INCLUDE_DIR}/${dep})
        message(FATAL_ERROR "${ALIENGO_HOST_INCLUDE_DIR}/${dep} not found: install the host's ${dep} headers")
      endif()
      file(MAKE_DIRECTORY ${sdk_deps})
      file(CREATE_LINK ${ALIENGO_HOST_INCLUDE_DIR}/${dep} ${sdk_deps}/${dep} SYMBOLIC)
    endforeach()
    target_include_directories(aliengo_excitation SYSTEM PRIVATE ${sdk_deps})
    # liblcm is needed only by libunitree_legged_sdk.so, at run time on the robot: link without it.
    target_link_options(aliengo_excitation PRIVATE -Wl,--allow-shlib-undefined)
    # On the robot the SDK library sits next to the binary: copy it there and look for it there only.
    set_target_properties(aliengo_excitation PROPERTIES BUILD_WITH_INSTALL_RPATH ON INSTALL_RPATH "$ORIGIN")
    add_custom_command(TARGET aliengo_excitation POST_BUILD
                       COMMAND ${CMAKE_COMMAND} -E copy_if_different ${UNITREE_SDK_LIB} $<TARGET_FILE_DIR:aliengo_excitation>)
    # The conda cross-compiler adds an rpath to its own lib/ on every link; on the robot only $ORIGIN makes sense.
    find_program(PATCHELF patchelf)
    if(PATCHELF)
      add_custom_command(TARGET aliengo_excitation POST_BUILD
                         COMMAND ${PATCHELF} --set-rpath "$ORIGIN" $<TARGET_FILE:aliengo_excitation> VERBATIM)
    endif()
  else()
    # The SDK needs liblcm (and boost headers); both are on the robot's onboard PC.
    find_library(LCM_LIBRARY lcm)
    if(NOT LCM_LIBRARY)
      message(FATAL_ERROR "liblcm not found: install lcm, or configure with -DALIENGO_WITH_SDK=OFF for --fake only")
    endif()
    target_link_libraries(aliengo_excitation PRIVATE ${LCM_LIBRARY})
    set_target_properties(aliengo_excitation PROPERTIES BUILD_RPATH ${UNITREE_SDK_DIR}/lib/cpp/${UNITREE_ARCH})
  endif()
endif()

if(ALIENGO_BUILD_TESTS)
  FetchContent_Declare(doctest GIT_REPOSITORY https://github.com/doctest/doctest GIT_TAG v2.5.3 GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(doctest)
  enable_testing()
  add_executable(tests tests/main.cpp tests/test_excitation.cpp tests/test_config.cpp tests/test_controller.cpp
                       tests/test_recorder.cpp)
  target_link_libraries(tests PRIVATE excitation_core doctest::doctest)
  add_test(NAME tests COMMAND tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
endif()
