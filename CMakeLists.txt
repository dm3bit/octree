cmake_minimum_required(VERSION 3.20)

project(octree LANGUAGES C)

option(OCTREE_ENABLE_IPO
    "Enable interprocedural optimization (LTO)"
    ON
)

# Library
add_library(octree STATIC
    src/octree.c
    src/geometry.c
    src/grid.c
    src/morton.c
    src/morton_grid.c
)

target_compile_features(octree
    PUBLIC c_std_17
)

set_target_properties(octree PROPERTIES
    C_EXTENSIONS OFF
)

target_include_directories(octree
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

# Compiler warnings
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(octree PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Wconversion
        -Wshadow
    )
elseif(MSVC)
    target_compile_options(octree PRIVATE
        /W4
    )
endif()

# Preserve predictable floating-point behavior
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(octree PRIVATE
        -fno-fast-math
        -ffp-contract=off
    )
endif()

# Math library (Unix)
if(UNIX)
    target_link_libraries(octree PUBLIC m)
endif()

# Interprocedural optimization (LTO)
if(OCTREE_ENABLE_IPO)
    include(CheckIPOSupported)

    check_ipo_supported(
        RESULT OCTREE_IPO_SUPPORTED
        OUTPUT OCTREE_IPO_ERROR
        LANGUAGES C
    )

    if(OCTREE_IPO_SUPPORTED)
        set_target_properties(octree PROPERTIES
            INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE
            INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO TRUE
            INTERPROCEDURAL_OPTIMIZATION_MINSIZEREL TRUE
        )

        message(STATUS "Octree: IPO/LTO enabled for optimized builds")
    else()
        message(WARNING
            "Octree: IPO/LTO is not supported: ${OCTREE_IPO_ERROR}"
        )
    endif()
endif()

# Tests
include(CTest)

if(BUILD_TESTING)
    add_subdirectory(tests)
endif()