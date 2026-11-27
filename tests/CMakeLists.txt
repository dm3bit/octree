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

# Test executable configuration
function(octree_add_test target source)

    add_executable(${target}
        ${source}
    )

    target_link_libraries(${target}
        PRIVATE
            octree
            octree_unity
    )

    target_include_directories(${target}
        PRIVATE
            ${PROJECT_SOURCE_DIR}/src
    )

    set_target_properties(${target} PROPERTIES
        C_EXTENSIONS OFF
    )

    # Compiler warnings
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

    # Interprocedural optimization
    if(OCTREE_ENABLE_IPO AND OCTREE_IPO_SUPPORTED)
        set_target_properties(${target} PROPERTIES
            INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE
            INTERPROCEDURAL_OPTIMIZATION_RELWITHDEBINFO TRUE
            INTERPROCEDURAL_OPTIMIZATION_MINSIZEREL TRUE
        )
    endif()

    add_test(
        NAME ${target}
        COMMAND ${target}
    )

endfunction()

# Test suites
octree_add_test(test_geometry test_geometry.c)
octree_add_test(test_grid test_grid.c)
octree_add_test(test_morton test_morton.c)
octree_add_test(test_morton_grid test_morton_grid.c)
octree_add_test(test_partition test_partition.c)
octree_add_test(test_static_tree test_static_tree.c)
octree_add_test(test_static_tree_builder test_static_tree_builder.c)
octree_add_test(test_static_tree_query test_static_tree_query.c)


add_executable(test_subtree_acceptance
    test_subtree_acceptance.c
    ${PROJECT_SOURCE_DIR}/benchmarks/experimental/static_tree_query_baseline.c
)

target_include_directories(test_subtree_acceptance PRIVATE
    ${PROJECT_SOURCE_DIR}/src
    ${PROJECT_SOURCE_DIR}/benchmarks
    ${PROJECT_SOURCE_DIR}/benchmarks/experimental
)

target_link_libraries(test_subtree_acceptance PRIVATE
    octree
)

target_compile_features(test_subtree_acceptance PRIVATE
    c_std_17
)

add_test(
    NAME test_subtree_acceptance
    COMMAND test_subtree_acceptance
)