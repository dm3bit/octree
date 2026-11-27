# Include after the existing octree_upstream target and C++ IPO checks.
if(OCTREE_BUILD_UPSTREAM_BENCHMARKS AND UNIX)
    add_executable(bench_upstream_completed
        ${CMAKE_CURRENT_LIST_DIR}/bench_upstream_completed.cpp)
    target_link_libraries(bench_upstream_completed PRIVATE
        octree_benchmark_common octree_upstream)
    octree_configure_benchmark_target(bench_upstream_completed)
    target_compile_features(bench_upstream_completed PRIVATE cxx_std_20)
    set_target_properties(bench_upstream_completed PROPERTIES CXX_EXTENSIONS OFF)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(bench_upstream_completed PRIVATE -fno-fast-math -ffp-contract=off)
    endif()
endif()
