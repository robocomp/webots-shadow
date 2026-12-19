# Zero-copy DDS media plane (rc::media) — the shared lib in active_inference/common/media_transport.
# This component is NOT a DSR agent, so FastDDS is linked standalone.
set(MEDIA_TRANSPORT_DIR ${CMAKE_CURRENT_LIST_DIR}/../../../../active_inference/common/media_transport)
include(${MEDIA_TRANSPORT_DIR}/idl_sources.cmake)   # AI_COMMON_IDL_SOURCES

# Sources set
LIST(APPEND SOURCES
    ../src/specificworker.cpp
    ../src/mujoco_backend.cpp
    ../src/simulator_backend.cpp
    ../src/remote_backend.cpp
    ../src/media_plane.cpp
    # LiDAR robot-body self-filter, copied VERBATIM from robocomp-robolab lidar3d_dds (2026-10-10) so
    # the cloud is filtered exactly as the driver filtered it.
    ../src/mesh_filter.cpp
    ../src/urdf_mesh_loader.cpp
    ../src/webots_proto_loader.cpp
    ${MEDIA_TRANSPORT_DIR}/media_transport.cpp
    ${AI_COMMON_IDL_SOURCES}
)

# Headers set
LIST(APPEND HEADERS
    ../src/specificworker.h
    ../src/simulator_types.h
    ../src/simulator_backend.h
    ../src/mujoco_backend.h
    ../src/media_plane.h
    ../src/media_descriptor_servant.h
    ../src/mesh_filter.h
    ../src/urdf_mesh_loader.h
    ../src/webots_proto_loader.h
    fixedsizedeque.h
)

LIST(APPEND LIBS ${LIBS})

# NO -march=native: the media plane is shared with the DSR fleet, and active_inference/CLAUDE.md bans
# it there (it changes Eigen's alignment and so sizeof of shared types). webots-bridge used it.
add_compile_options(
    -O3
    -fno-plt
    -fomit-frame-pointer
    -funroll-loops
)
add_definitions(-fmax-errors=1 -Wno-unknown-pragmas)

INCLUDE( $ENV{ROBOCOMP}/cmake/modules/opencv4.cmake )

include_directories(${MEDIA_TRANSPORT_DIR})
find_package(fastcdr REQUIRED)
find_package(fastdds REQUIRED)
find_package(OpenMP REQUIRED)
LIST(APPEND LIBS ${LIBS} fastdds fastcdr embree4 assimp tinyxml2 OpenMP::OpenMP_CXX)

if(SHADOW_BRIDGE_WITH_MUJOCO)
    list(APPEND SOURCES ../src/mujoco_cameras.cpp)
    list(APPEND LIBS EGL GL)
    set(MUJOCO_ROOT ${CMAKE_CURRENT_LIST_DIR}/../third_party/mujoco)
    find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h
              PATHS ${MUJOCO_ROOT}/usr/include /usr/include REQUIRED)
    find_library(MUJOCO_LIBRARY mujoco
                 PATHS ${MUJOCO_ROOT}/usr/lib/x86_64-linux-gnu /usr/lib/x86_64-linux-gnu REQUIRED)
    include_directories(${MUJOCO_INCLUDE_DIR})
    set(CMAKE_BUILD_RPATH "${MUJOCO_ROOT}/usr/lib/x86_64-linux-gnu;${CMAKE_BUILD_RPATH}")
    # The locally extracted MuJoCo links liblodepng transitively. RUNPATH
    # only resolves direct dependencies, so explicitly link the local library.
    set(SHADOW_PNG "${MUJOCO_ROOT}/usr/lib/x86_64-linux-gnu/liblodepng.so.0")
    if(EXISTS "${SHADOW_PNG}" AND MUJOCO_LIBRARY MATCHES "/third_party/mujoco/")
        link_libraries("-Wl,--push-state,--no-as-needed" "${SHADOW_PNG}" "-Wl,--pop-state")
    endif()
    add_compile_definitions(SHADOW_BRIDGE_WITH_MUJOCO)
    LIST(APPEND LIBS ${MUJOCO_LIBRARY})
    add_executable(scene_smoke EXCLUDE_FROM_ALL ../tools/mujoco_smoke_test.cpp)
    target_link_libraries(scene_smoke PRIVATE ${MUJOCO_LIBRARY} embree4)
    add_executable(apartment_view EXCLUDE_FROM_ALL ../tools/apartment_view.cpp)
    target_link_libraries(apartment_view PRIVATE ${MUJOCO_LIBRARY} EGL)
    add_executable(check_threerooms EXCLUDE_FROM_ALL ../tools/check_threerooms.cpp
                   ${MEDIA_TRANSPORT_DIR}/media_transport.cpp ${AI_COMMON_IDL_SOURCES})
    target_compile_features(check_threerooms PRIVATE cxx_std_23)
    target_link_libraries(check_threerooms PRIVATE fastdds fastcdr)
endif()

# Webots controller libraries
set(WEBOTS_HOME "/usr/local/webots")
link_directories(${WEBOTS_HOME}/lib/controller)
SET (LIBS ${LIBS} -L/usr/local/webots/lib/controller Controller CppController)
include_directories(${WEBOTS_HOME}/include/controller/c ${WEBOTS_HOME}/include/controller/cpp)

add_executable(check_remote EXCLUDE_FROM_ALL ../tools/check_remote.cpp ../src/remote_backend.cpp
               $ENV{ROBOCOMP}/classes/ConfigLoader/ConfigLoader.cpp)
target_link_libraries(check_remote PRIVATE Qt6::Core embree4)
