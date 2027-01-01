# Command-line tools. Both carry self-tests that CTest runs when the
# test suites are built.
foreach(tool m3replay m3lockstep)
    add_executable(${tool} ${tool}.c)
    target_link_libraries(${tool} PRIVATE maul3d)
    maul_apply_flags(${tool})
    # The tools read and write files with standard fopen, which the Windows
    # C runtime reports as deprecated in favor of its own fopen_s.
    if(WIN32)
        target_compile_definitions(${tool} PRIVATE _CRT_SECURE_NO_WARNINGS)
    endif()
endforeach()

# A search over random ground for the nightly run, and for a change to the
# contacts or the sweep. It is no part of an install.
add_executable(ground_search ground_search.c ground_search_deep.c ground_search_ground.c
               ground_search_long.c ground_search_movers.c ground_search_rough.c
               ground_search_voxels.c)
target_link_libraries(ground_search PRIVATE maul3d)
maul_apply_flags(ground_search)
if(WIN32)
    target_compile_definitions(ground_search PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()

# What physics says, asked of the engine over a range of sizes and rates. It is
# no part of an install either.
add_executable(laws laws.c laws_common.c laws_crowd.c laws_heaps.c laws_thin.c laws_reference.c
               laws_scenes.c)
target_link_libraries(laws PRIVATE maul3d)
maul_apply_flags(laws)
if(WIN32)
    target_compile_definitions(laws PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()

if(MAUL3D_INSTALL)
    install(TARGETS m3replay m3lockstep RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

if(MAUL3D_BUILD_TESTS)
    add_test(NAME replaytool COMMAND m3replay selftest)
    add_test(NAME replaydiff COMMAND m3replay difftest)
    add_test(NAME replaysize COMMAND m3replay sizetest)
    add_test(NAME lockstep COMMAND m3lockstep)
    # Each labeled by its own name, as maul_add_test labels a suite.
    foreach(name replaytool replaydiff replaysize lockstep)
        set_tests_properties(${name} PROPERTIES LABELS ${name})
    endforeach()
endif()
