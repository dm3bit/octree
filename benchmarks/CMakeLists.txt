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

octree_add_benchmark(bench_smoke bench_smoke.c)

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