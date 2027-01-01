cmake_minimum_required(VERSION 3.22)

include(cmake/ReadVersion.cmake)
maul_read_version(${CMAKE_CURRENT_SOURCE_DIR}/include/maul3d/base.h M3 MAUL_VERSION)
project(maul3d
    VERSION ${MAUL_VERSION}
    DESCRIPTION "Deterministic 3D physics with bit-exact rollback, replay and voxel destruction"
    LANGUAGES C)

# The family modules and checks read the library's names from here.
set(MAUL_LIBRARY maul3d)
set(MAUL_API_PREFIX m3)
set(MAUL_MACRO_PREFIX M3)
set(MAUL_TITLE "Maul3D")
set(MAUL_PREFIX MAUL3D)

option(MAUL3D_BUILD_TESTS "Build the test suites" ${PROJECT_IS_TOP_LEVEL})
option(MAUL3D_BUILD_SAMPLES "Build the samples" ${PROJECT_IS_TOP_LEVEL})
option(MAUL3D_BUILD_BENCH "Build the benchmarks" ${PROJECT_IS_TOP_LEVEL})
option(MAUL3D_BUILD_TOOLS "Build the command-line tools" ${PROJECT_IS_TOP_LEVEL})
option(MAUL3D_BUILD_TESTBED "Build the interactive testbed (fetches raylib)" OFF)
option(MAUL3D_BUILD_SHARED "Build a shared library instead of a static one" OFF)
option(MAUL3D_INSTALL "Generate install rules" ${PROJECT_IS_TOP_LEVEL})
option(MAUL3D_WERROR "Treat compiler warnings as errors" OFF)
option(MAUL3D_SANITIZE "Instrument with AddressSanitizer and UBSan" OFF)
option(MAUL3D_TSAN "Instrument with ThreadSanitizer" OFF)
option(MAUL3D_COVERAGE "Instrument for gcov coverage" OFF)
option(MAUL3D_FUZZ "Build the libFuzzer targets (Clang only)" OFF)
option(MAUL3D_TEST_PACKAGE "Test the installed package by building samples/minimal against it" OFF)
option(MAUL3D_DIFFERENTIAL "Build the Jolt differential (fetches Jolt Physics)" OFF)

# Engine-specific options.
set(MAUL3D_SIMD "auto" CACHE STRING "SIMD backend: auto or scalar")
set_property(CACHE MAUL3D_SIMD PROPERTY STRINGS auto scalar)

# Every executable (tests, samples, benchmarks, tools) lands in the top
# of the build tree, so scripts and CI find them in one place.
if(PROJECT_IS_TOP_LEVEL)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_BINARY_DIR})
endif()

include(GNUInstallDirs)
include(cmake/CompilerFlags.cmake)
include(cmake/Library.cmake)
include(cmake/Testing.cmake)

# x64 builds use AVX2 and FMA unless the portable scalar backend is
# chosen; every backend produces identical results. A 32-bit build on an
# x64 host keeps the host's processor name, so the pointer size decides.
if(MAUL3D_SIMD STREQUAL "scalar")
    list(APPEND MAUL_EXTRA_DEFINITIONS MAUL3D_SIMD_FORCE_SCALAR=1)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64" AND CMAKE_SIZEOF_VOID_P EQUAL 8)
    if(MSVC)
        set(MAUL_ARCH_FLAGS /arch:AVX2)
    else()
        set(MAUL_ARCH_FLAGS -mavx2 -mfma)
    endif()
    list(APPEND MAUL_EXTRA_DEFINITIONS MAUL3D_BUILT_FOR_AVX2=1)
endif()

if(MAUL3D_BUILD_SHARED)
    set(MAUL_LIBRARY_KIND SHARED)
else()
    set(MAUL_LIBRARY_KIND STATIC)
endif()
add_library(maul3d ${MAUL_LIBRARY_KIND}
    src/allocator.c
    src/body.c
    src/body_motion.c
    src/body_read.c
    src/body_sleep.c
    src/body_state.c
    src/broad_phase.c
    src/bullets.c
    src/character.c
    src/contact_kernel.c
    src/contact_mass.c
    src/contact_meet.c
    src/contact_prepare.c
    src/contact_push.c
    src/contact_ahead.c
    src/contact_seams.c
    src/contact_surface.c
    src/contact_solver.c
    src/contact_update.c
    src/kept_contact.c
    src/continuous.c
    src/core.c
    src/destruction.c
    src/diff.c
    src/distance.c
    src/distance_joint_params.c
    src/draw.c
    src/dynamic_tree.c
    src/fast_bodies.c
    src/format_layout.c
    src/fpenv.c
    src/further.c
    src/generic_joint_params.c
    src/hash.c
    src/heightfield_paint.c
    src/heightfield_window.c
    src/hull.c
    src/hull_sat.c
    src/island.c
    src/integrate.c
    src/joint.c
    src/joint_create.c
    src/joint_distance.c
    src/joint_weld.c
    src/joint_gear.c
    src/joint_generic.c
    src/joint_lanes.c
    src/joint_lever.c
    src/joint_motor.c
    src/joint_parallel.c
    src/joint_params.c
    src/joint_prismatic.c
    src/joint_pulley.c
    src/joint_revolute.c
    src/joint_order.c
    src/joint_row.c
    src/joint_solver.c
    src/joint_spherical.c
    src/joint_wheel.c
    src/journal.c
    src/journal_replay.c
    src/journal_replay_actors.c
    src/journal_replay_joints.c
    src/journal_replay_shapes.c
    src/key_sort.c
    src/manifold.c
    src/manifold_mesh.c
    src/manifold_voxel.c
    src/math_functions.c
    src/mesh_bvh.c
    src/mesh_dense.c
    src/mesh_weld.c
    src/misuse.c
    src/motor_joint_params.c
    src/mover.c
    src/mover_exit.c
    src/mover_plane.c
    src/mover_solve.c
    src/moving.c
    src/narrowphase.c
    src/pair_list.c
    src/pair_rank.c
    src/pair_search.c
    src/parallel.c
    src/query.c
    src/query_proxy.c
    src/quickhull.c
    src/ray_hull.c
    src/ray_seam.c
    src/raycast.c
    src/replay.c
    src/rigid_flow.c
    src/rigid_flow_wide.c
    src/shape.c
    src/shape_bounds.c
    src/shape_cast.c
    src/shape_create.c
    src/shape_data.c
    src/shape_mass.c
    src/shape_params.c
    src/shape_state.c
    src/snapshot.c
    src/snapshot_header.c
    src/snapshot_links.c
    src/snapshot_mass.c
    src/snapshot_bounds.c
    src/snapshot_values.c
    src/snapshot_walk.c
    src/softbody.c
    src/softbody_answer.c
    src/softbody_contact.c
    src/softbody_cull.c
    src/softbody_edges.c
    src/softbody_hold.c
    src/softbody_pairs.c
    src/softbody_push.c
    src/softbody_solver.c
    src/softbody_spin.c
    src/solver.c
    src/solver_math.c
    src/spherical_joint_params.c
    src/state_check.c
    src/state_prefix.c
    src/state_table.c
    src/step_scratch.c
    src/submerged.c
    src/tree_rebuild.c
    src/triangle_contact.c
    src/vehicle.c
    src/vehicle_drivetrain.c
    src/voxel.c
    src/voxel_coverage.c
    src/voxel_patch.c
    src/voxel_fracture.c
    src/water.c
    src/wheel_joint_params.c
    src/world.c
    src/world_events.c
    src/world_hash.c
    src/world_state.c
    src/world_stats.c)
maul_configure_library(maul3d)
# sqrt, floor and their kin are the only libm functions the library calls.
if(NOT WIN32)
    target_link_libraries(maul3d PUBLIC m)
    set(MAUL_PKG_LIBS_PRIVATE "-lm")
endif()

# The CPU check must run on CPUs the backend does not support, so it is
# compiled without the architecture flags and linked into the library.
add_library(maul3d_cpu OBJECT src/cpu.c)
set(maul_saved_arch_flags "${MAUL_ARCH_FLAGS}")
set(MAUL_ARCH_FLAGS "")
maul_apply_flags(maul3d_cpu)
set(MAUL_ARCH_FLAGS "${maul_saved_arch_flags}")
target_include_directories(maul3d_cpu PRIVATE ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/src)
set_target_properties(maul3d_cpu PROPERTIES C_VISIBILITY_PRESET hidden POSITION_INDEPENDENT_CODE ON)
if(MAUL3D_BUILD_SHARED)
    target_compile_definitions(maul3d_cpu PRIVATE MAUL3D_SHARED maul3d_EXPORTS)
endif()
# cpu.c declares only its internal header; the public header comes first
# so m3GetSimdBackend and m3IsCpuBackendSupported keep their export.
if(MSVC)
    target_compile_options(maul3d_cpu PRIVATE /FImaul3d/base.h)
else()
    target_compile_options(maul3d_cpu PRIVATE -include maul3d/base.h)
endif()
target_sources(maul3d PRIVATE $<TARGET_OBJECTS:maul3d_cpu>)

# The fuzz targets: test/fuzz_<input>.c, run as fuzz_<input> <corpus dir>,
# and fuzz_seeds <dir>, which writes their seeds from test/fuzz_scene.h.
if(MAUL3D_FUZZ)
    if(NOT CMAKE_C_COMPILER_ID MATCHES "Clang" OR MSVC)
        message(FATAL_ERROR "MAUL3D_FUZZ needs Clang and its libFuzzer")
    endif()
    # The library is instrumented too: its coverage guides libFuzzer, and
    # the sanitizers watch its code, not only the targets'. Whatever links
    # it links the sanitizer runtimes. -fno-sanitize-recover=all makes
    # undefined behavior a crash libFuzzer stops on and saves; without it
    # UBSan prints and the run goes on.
    foreach(maul_lib maul3d maul3d_cpu)
        target_compile_options(${maul_lib} PRIVATE -fsanitize=fuzzer-no-link,address,undefined
                               -fno-sanitize-recover=all)
    endforeach()
    target_link_options(maul3d PUBLIC -fsanitize=address,undefined -fno-sanitize-recover=all)
    add_executable(fuzz_seeds test/fuzz_seeds.c)
    target_link_libraries(fuzz_seeds PRIVATE maul3d)
    # The seeds read the journal's op codes to check the session's tape.
    target_include_directories(fuzz_seeds PRIVATE ${PROJECT_SOURCE_DIR}/test ${PROJECT_SOURCE_DIR}/src)
    maul_apply_flags(fuzz_seeds)
    foreach(maul_input snapshot journal replay restore_step)
        add_executable(fuzz_${maul_input} test/fuzz_${maul_input}.c)
        target_link_libraries(fuzz_${maul_input} PRIVATE maul3d)
        target_include_directories(fuzz_${maul_input} PRIVATE ${PROJECT_SOURCE_DIR}/test)
        maul_apply_flags(fuzz_${maul_input})
        target_compile_options(fuzz_${maul_input} PRIVATE -fsanitize=fuzzer,address,undefined
                               -fno-sanitize-recover=all)
        target_link_options(fuzz_${maul_input} PRIVATE -fsanitize=fuzzer,address,undefined
                            -fno-sanitize-recover=all)
    endforeach()
endif()

if(MAUL3D_BUILD_TESTS)
    enable_testing()
    add_subdirectory(test)
endif()
if(MAUL3D_BUILD_SAMPLES)
    add_subdirectory(samples)
endif()
if(MAUL3D_BUILD_BENCH)
    add_subdirectory(bench)
endif()
if(MAUL3D_BUILD_TOOLS AND EXISTS ${PROJECT_SOURCE_DIR}/tools/CMakeLists.txt)
    add_subdirectory(tools)
endif()
if(MAUL3D_BUILD_TESTBED)
    add_subdirectory(testbed)
endif()
# The Jolt differential, the one C++ program: Jolt Physics at its pinned
# release, built as a game ships it (no profiler, no debug renderer, no
# asserts), fetched for the tool alone and never linked into the library.
if(MAUL3D_DIFFERENTIAL)
    enable_language(CXX)
    include(FetchContent)
    foreach(off TARGET_UNIT_TESTS TARGET_HELLO_WORLD TARGET_PERFORMANCE_TEST TARGET_SAMPLES
                TARGET_VIEWER ENABLE_INSTALL ENABLE_ALL_WARNINGS ENABLE_OBJECT_STREAM
                PROFILER_IN_DEBUG_AND_RELEASE DEBUG_RENDERER_IN_DEBUG_AND_RELEASE
                GENERATE_DEBUG_SYMBOLS JPH_USE_DX12 JPH_USE_VK JPH_USE_MTL JPH_USE_CPU_COMPUTE)
        set(${off} OFF CACHE BOOL "" FORCE)
    endforeach()
    FetchContent_Declare(jolt GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics.git
                              GIT_TAG cf16769bb0ede9c45d57d06068ff0689e9702f5c # v5.7.0
                              SOURCE_SUBDIR Build)
    FetchContent_MakeAvailable(jolt)
    add_executable(jolt_differential tools/jolt_differential.cc)
    set_target_properties(jolt_differential PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
    target_link_libraries(jolt_differential PRIVATE maul3d Jolt)
    # Jolt builds with link-time optimization by default, as it ships; with
    # Clang its objects are LLVM bitcode, which only LLVM's linker reads.
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang" AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
        find_program(MAUL3D_LLD NAMES ld.lld ld.lld-20 REQUIRED)
        target_link_options(jolt_differential PRIVATE --ld-path=${MAUL3D_LLD})
    endif()
endif()
if(MAUL3D_INSTALL)
    include(cmake/Install.cmake)
endif()
if(MAUL3D_TEST_PACKAGE AND MAUL3D_INSTALL AND MAUL3D_BUILD_TESTS)
    add_test(NAME package
        COMMAND ${CMAKE_COMMAND} -DBINARY_DIR=${PROJECT_BINARY_DIR} -DSOURCE_DIR=${PROJECT_SOURCE_DIR}
                -DGENERATOR=${CMAKE_GENERATOR} -DC_COMPILER=${CMAKE_C_COMPILER}
                -P ${PROJECT_SOURCE_DIR}/cmake/PackageTest.cmake)
    set_tests_properties(package PROPERTIES LABELS package)
endif()
