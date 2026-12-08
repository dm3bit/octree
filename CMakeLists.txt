cmake_minimum_required(VERSION 3.20)

project(octree
    VERSION 0.1.0
    DESCRIPTION "High-performance static 3D spatial indexing library"
    LANGUAGES C
)

# Project mode (compatible with CMake 3.20)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(OCTREE_IS_TOP_LEVEL ON)
else()
    set(OCTREE_IS_TOP_LEVEL OFF)
endif()

option(OCTREE_BUILD_TESTS
    "Build octree tests"
    ${OCTREE_IS_TOP_LEVEL}
)

option(OCTREE_INSTALL
    "Generate octree installation rules"
    ${OCTREE_IS_TOP_LEVEL}
)

option(OCTREE_ENABLE_IPO
    "Enable interprocedural optimization (LTO)"
    ON
)

option(OCTREE_BUILD_BENCHMARKS
    "Build octree benchmarks"
    OFF
)

option(
    OCTREE_BUILD_UPSTREAM_BENCHMARKS
    "Build benchmarks against upstream OrthoTree"
    OFF
)

option(OCTREE_ENABLE_CLANG_FORMAT
    "Enable clang-format development targets"
    ${OCTREE_IS_TOP_LEVEL}
)

option(OCTREE_ENABLE_CLANG_TIDY
    "Enable clang-tidy static analysis"
    OFF
)

include(GNUInstallDirs)

# Library
add_library(octree STATIC
    src/octree.c
    src/entity_compaction.c
    src/geometry.c
    src/geometry_prepared.c
    src/geometry_query_batch.c
    src/grid.c
    src/morton.c
    src/morton_grid.c
    src/partition.c
    src/static_tree.c
    src/static_tree_builder.c
    src/static_tree_bounds.c
    src/static_tree_query.c
    src/static_tree_query_aabb.c
    src/static_tree_query_entities.c
)

add_library(octree::octree ALIAS octree)

target_compile_features(octree
    PUBLIC c_std_17
)

set_target_properties(octree PROPERTIES
    C_EXTENSIONS OFF
    POSITION_INDEPENDENT_CODE ON
)

target_include_directories(octree
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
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
        /fp:precise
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
    target_link_libraries(octree PRIVATE m)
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
if(OCTREE_IS_TOP_LEVEL)
    include(CTest)
endif()

if(OCTREE_BUILD_TESTS AND
   (NOT DEFINED BUILD_TESTING OR BUILD_TESTING))
    enable_testing()
    add_subdirectory(tests)
endif()

if(OCTREE_BUILD_BENCHMARKS)
    if(OCTREE_BUILD_UPSTREAM_BENCHMARKS)
        enable_language(CXX)
    endif()

    add_subdirectory(benchmarks)
endif()

# Installation and package discovery
if(OCTREE_INSTALL)
    include(CMakePackageConfigHelpers)

    set(OCTREE_INSTALL_CMAKEDIR "${CMAKE_INSTALL_LIBDIR}/cmake/octree")

    install(TARGETS octree
        EXPORT octreeTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    )

    install(DIRECTORY include/octree
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
        FILES_MATCHING PATTERN "*.h"
    )

    install(EXPORT octreeTargets
        FILE octreeTargets.cmake
        NAMESPACE octree::
        DESTINATION ${OCTREE_INSTALL_CMAKEDIR}
    )

    configure_package_config_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/octreeConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/octreeConfig.cmake
        INSTALL_DESTINATION ${OCTREE_INSTALL_CMAKEDIR}
    )

    write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/octreeConfigVersion.cmake
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY ExactVersion
    )

    install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/octreeConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/octreeConfigVersion.cmake
        DESTINATION ${OCTREE_INSTALL_CMAKEDIR}
    )
endif()

if(OCTREE_ENABLE_CLANG_FORMAT)
    include(cmake/ClangFormat.cmake)
endif()

if(OCTREE_ENABLE_CLANG_TIDY)
    find_program(OCTREE_CLANG_TIDY_EXECUTABLE
        NAMES clang-tidy
        REQUIRED
    )

    set_target_properties(octree PROPERTIES
        C_CLANG_TIDY "${OCTREE_CLANG_TIDY_EXECUTABLE}"
    )
endif()