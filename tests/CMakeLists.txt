# Unity
add_library(octree_unity STATIC
    ${PROJECT_SOURCE_DIR}/vendors/unity/src/unity.c
)

target_include_directories(octree_unity
    SYSTEM PUBLIC
        ${PROJECT_SOURCE_DIR}/vendors/unity/src
)

target_compile_features(octree_unity
    PUBLIC c_std_17
)

target_compile_definitions(octree_unity
    PUBLIC
        UNITY_INCLUDE_DOUBLE
        UNITY_SUPPORT_64
)

set_target_properties(octree_unity PROPERTIES
    C_EXTENSIONS OFF
)

# Common configuration for Unity and standalone tests.
function(octree_configure_test target)
    target_link_libraries(${target} PRIVATE octree::octree)
    target_compile_features(${target} PRIVATE c_std_17)
    set_target_properties(${target} PROPERTIES C_EXTENSIONS OFF)

    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Wpedantic -Wconversion -Wshadow
            -fno-fast-math -ffp-contract=off
        )
    elseif(MSVC)
        target_compile_options(${target} PRIVATE /W4 /fp:precise)
    endif()

    if(OCTREE_ENABLE_IPO AND OCTREE_IPO_SUPPORTED)
        set_target_properties(${target} PROPERTIES
            INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE
            INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO TRUE
            INTERPROCEDURAL_OPTIMIZATION_MINSIZEREL TRUE
        )
    endif()

    add_test(NAME ${target} COMMAND ${target})
endfunction()

function(octree_add_test target source)
    add_executable(${target} ${source})
    target_link_libraries(${target} PRIVATE octree_unity)
    target_include_directories(${target} PRIVATE ${PROJECT_SOURCE_DIR}/src)
    octree_configure_test(${target})
endfunction()

function(octree_add_standalone_test target source)
    add_executable(${target} ${source})
    octree_configure_test(${target})
endfunction()

# Core Unity suites.
octree_add_test(test_geometry test_geometry.c)
octree_add_test(test_grid test_grid.c)
octree_add_test(test_morton test_morton.c)
octree_add_test(test_morton_grid test_morton_grid.c)
octree_add_test(test_partition test_partition.c)
octree_add_test(test_static_tree test_static_tree.c)
octree_add_test(test_static_tree_builder test_static_tree_builder.c)
octree_add_test(test_static_tree_query test_static_tree_query.c)

# Shared deterministic fixtures and independent visibility oracle.
# This target does not require OCTREE_BUILD_BENCHMARKS or ubench.
add_library(octree_test_fixtures STATIC
    ${PROJECT_SOURCE_DIR}/benchmarks/benchmark_common.c
)
target_link_libraries(octree_test_fixtures PUBLIC octree::octree)
target_include_directories(octree_test_fixtures PUBLIC
    ${PROJECT_SOURCE_DIR}/benchmarks
    ${PROJECT_SOURCE_DIR}/src
)
target_compile_features(octree_test_fixtures PRIVATE c_std_17)
set_target_properties(octree_test_fixtures PROPERTIES C_EXTENSIONS OFF)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(octree_test_fixtures PRIVATE
        -fno-fast-math -ffp-contract=off
    )
elseif(MSVC)
    target_compile_options(octree_test_fixtures PRIVATE /fp:precise)
endif()

foreach(target IN ITEMS
    test_subtree_acceptance
    test_query_pipeline
    test_static_tree_bounds
    test_static_tree_integration
)
    octree_add_standalone_test(${target} ${target}.c)

    target_include_directories(${target} PRIVATE
        ${PROJECT_SOURCE_DIR}/src
    )
endforeach()

target_link_libraries(test_static_tree_bounds PRIVATE
    octree_test_fixtures
)

target_link_libraries(test_static_tree_integration PRIVATE
    octree_test_fixtures
)

octree_add_standalone_test(test_octree test_octree.c)

octree_add_standalone_test(test_query_aabb test_query_aabb.c)
