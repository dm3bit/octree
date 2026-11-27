# ubench

add_library(octree_ubench INTERFACE)

target_include_directories(octree_ubench SYSTEM INTERFACE
    ${PROJECT_SOURCE_DIR}/vendors/ubench
)

if(UNIX)
    target_compile_definitions(octree_ubench INTERFACE
        _POSIX_C_SOURCE=200809L
    )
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
            /fp:precise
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
    octree::octree
)

target_include_directories(octree_benchmark_common PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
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

# Production benchmarks

octree_add_benchmark(
    bench_static_tree_builder
    bench_static_tree_builder.c
)

octree_add_benchmark(
    bench_frustum_culling
    bench_frustum_culling.c
)

# Optional upstream comparison

if(OCTREE_BUILD_UPSTREAM_BENCHMARKS AND UNIX)

    add_library(octree_upstream INTERFACE)

    target_include_directories(octree_upstream SYSTEM INTERFACE
        ${PROJECT_SOURCE_DIR}/vendors/orthotree/include
    )

    target_compile_features(octree_upstream INTERFACE
        cxx_std_20
    )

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
    endif()

    include(${CMAKE_CURRENT_SOURCE_DIR}/bench_upstream_completed.cmake)

endif()