# ubench

add_library(octree_ubench INTERFACE)

target_include_directories(octree_ubench SYSTEM INTERFACE
    ${PROJECT_SOURCE_DIR}/vendors/ubench
)

if(UNIX)
    target_compile_definitions(octree_ubench INTERFACE
        _POSIX_C_SOURCE=200809L
    )
endif()

if(UNIX)
    target_link_libraries(octree_ubench INTERFACE m)
endif()

# Common compiler configuration

function(octree_configure_benchmark_target target)
    target_compile_features(${target} PRIVATE
        c_std_17
    )

    set_target_properties(${target} PROPERTIES
        C_EXTENSIONS OFF
    )

    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE
            -Wall
            -Wextra
            -Wpedantic
            -Wconversion
            -Wshadow
            -fno-fast-math
            -ffp-contract=off
        )
    elseif(MSVC)
        target_compile_options(${target} PRIVATE
            /W4
        )
    endif()

    if(OCTREE_ENABLE_IPO AND OCTREE_IPO_SUPPORTED)
        set_target_properties(${target} PROPERTIES
            INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE
            INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO TRUE
            INTERPROCEDURAL_OPTIMIZATION_MINSIZEREL TRUE
        )
    endif()
endfunction()

# Common benchmark utilities

add_library(octree_benchmark_common STATIC
    benchmark_common.c
)

target_link_libraries(octree_benchmark_common PUBLIC
    octree
)

target_include_directories(octree_benchmark_common PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/src
)

target_compile_features(octree_benchmark_common PUBLIC
    c_std_17
)

octree_configure_benchmark_target(
    octree_benchmark_common
)

# Benchmark registration

function(octree_add_benchmark target source)
    add_executable(${target} ${source})

    target_link_libraries(${target} PRIVATE
        octree_benchmark_common
        octree_ubench
    )

    octree_configure_benchmark_target(${target})
endfunction()

# Benchmarks

octree_add_benchmark(
    bench_smoke
    bench_smoke.c
)

octree_add_benchmark(
    bench_static_tree_builder
    bench_static_tree_builder.c
)

octree_add_benchmark(
    bench_frustum_culling
    bench_frustum_culling.c
)

if(OCTREE_BUILD_UPSTREAM_BENCHMARKS)

    add_library(octree_upstream INTERFACE)

    target_include_directories(octree_upstream SYSTEM INTERFACE
        ${PROJECT_SOURCE_DIR}/vendors/orthotree/include
    )

    target_compile_features(octree_upstream INTERFACE
        cxx_std_20
    )

    add_executable(bench_upstream
        bench_upstream.cpp
    )

    target_link_libraries(bench_upstream PRIVATE
        octree_benchmark_common
        octree_ubench
        octree_upstream
    )

    set_target_properties(bench_upstream PROPERTIES
        CXX_EXTENSIONS OFF
    )

    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(bench_upstream PRIVATE
            -Wall
            -Wextra
            -Wpedantic
            -Wconversion
            -Wshadow
            -fno-fast-math
            -ffp-contract=off
        )
    elseif(MSVC)
        target_compile_options(bench_upstream PRIVATE
            /W4
        )
    endif()

    if(OCTREE_ENABLE_IPO AND OCTREE_IPO_SUPPORTED)

        include(CheckIPOSupported)

        check_ipo_supported(
            RESULT OCTREE_UPSTREAM_IPO_SUPPORTED
            OUTPUT OCTREE_UPSTREAM_IPO_ERROR
            LANGUAGES C CXX
        )

        if(NOT OCTREE_UPSTREAM_IPO_SUPPORTED)
            message(FATAL_ERROR
                "Mixed C/C++ IPO is not supported: "
                "${OCTREE_UPSTREAM_IPO_ERROR}"
            )
        endif()

        set_target_properties(bench_upstream PROPERTIES
            INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE
            INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO TRUE
            INTERPROCEDURAL_OPTIMIZATION_MINSIZEREL TRUE
        )

    endif()

endif()

# Experimental geometry library

add_library(octree_geometry_experimental STATIC
    experimental/geometry_batch.c
    experimental/geometry_batch_aosoa.c
    experimental/geometry_batch_frustum.c
    experimental/geometry_batch_indexed.c
    experimental/geometry_batch_prepared.c
    experimental/geometry_batch_selection.c
    experimental/geometry_compaction.c
    experimental/geometry_pipeline.c
    experimental/static_tree_query_prepared.c
    experimental/static_tree_query_hybrid.c
)

target_include_directories(octree_geometry_experimental PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/experimental
)

target_include_directories(octree_geometry_experimental PRIVATE
    ${PROJECT_SOURCE_DIR}/src
)

target_link_libraries(octree_geometry_experimental PUBLIC
    octree
)

octree_configure_benchmark_target(
    octree_geometry_experimental
)


# Compiler vectorization diagnostics

if(OCTREE_BENCHMARK_VECTORIZATION_REPORT)

    if(CMAKE_C_COMPILER_ID STREQUAL "GNU")

        target_compile_options(octree_geometry_experimental PRIVATE
            -fopt-info-vec-optimized
            -fopt-info-vec-missed
        )

    elseif(CMAKE_C_COMPILER_ID MATCHES "Clang")

        target_compile_options(octree_geometry_experimental PRIVATE
            -Rpass=loop-vectorize
            -Rpass-missed=loop-vectorize
            -Rpass-analysis=loop-vectorize
            -Rpass=slp-vectorizer
        )

    endif()

endif()


# Disable automatic vectorization

if(OCTREE_BENCHMARK_DISABLE_VECTORIZATION)

    if(CMAKE_C_COMPILER_ID STREQUAL "GNU")

        target_compile_options(octree_geometry_experimental PRIVATE
            -fno-tree-vectorize
        )

    elseif(CMAKE_C_COMPILER_ID MATCHES "Clang")

        target_compile_options(octree_geometry_experimental PRIVATE
            -fno-vectorize
            -fno-slp-vectorize
        )

    elseif(MSVC)

        target_compile_options(octree_geometry_experimental PRIVATE
            /Qvec-
        )

    endif()

endif()


# Host-specific compiler optimizations

if(OCTREE_BENCHMARK_NATIVE_ARCH)

    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")

        target_compile_options(octree_geometry_experimental PRIVATE
            -march=native
        )

    else()

        message(WARNING
            "Native architecture optimization is not configured "
            "for ${CMAKE_C_COMPILER_ID}"
        )

    endif()

endif()


# Geometry benchmark

octree_add_benchmark(
    bench_geometry
    bench_geometry.c
)

target_link_libraries(bench_geometry PRIVATE
    octree_geometry_experimental
)

octree_add_benchmark(
    bench_geometry_frustum
    bench_geometry_frustum.c
)

target_link_libraries(bench_geometry_frustum PRIVATE
    octree_geometry_experimental
)

octree_add_benchmark(
    bench_geometry_indexed
    bench_geometry_indexed.c
)

target_link_libraries(bench_geometry_indexed PRIVATE
    octree_geometry_experimental
)

add_executable(profile_frustum_culling
    profile_frustum_culling.c
    experimental/static_tree_query_profile.c
)

target_link_libraries(profile_frustum_culling PRIVATE
    octree_benchmark_common
)

octree_configure_benchmark_target(profile_frustum_culling)

add_executable(test_subtree_acceptance
    ${PROJECT_SOURCE_DIR}/tests/test_subtree_acceptance.c
    experimental/static_tree_query_baseline.c
)

target_include_directories(test_subtree_acceptance PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/experimental
)

target_link_libraries(test_subtree_acceptance PRIVATE
    octree_benchmark_common
)

octree_configure_benchmark_target(test_subtree_acceptance)

# Entire-subtree acceptance benchmark

octree_add_benchmark(
    bench_subtree_acceptance
    bench_subtree_acceptance.c
)

target_sources(bench_subtree_acceptance PRIVATE
    experimental/static_tree_query_baseline.c
)

octree_add_benchmark(
    bench_geometry_compaction
    bench_geometry_compaction.c
)

target_link_libraries(bench_geometry_compaction PRIVATE
    octree_geometry_experimental
)

octree_add_benchmark(
    bench_geometry_pipeline
    bench_geometry_pipeline.c
)

target_link_libraries(bench_geometry_pipeline PRIVATE
    octree_geometry_experimental
)

octree_add_benchmark(
    bench_static_tree_pipeline
    bench_static_tree_pipeline.c
)

target_link_libraries(bench_static_tree_pipeline PRIVATE
    octree_geometry_experimental
)