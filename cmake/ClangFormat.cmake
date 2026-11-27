find_program(OCTREE_CLANG_FORMAT_EXECUTABLE
    NAMES clang-format
)

if(NOT OCTREE_CLANG_FORMAT_EXECUTABLE)
    message(STATUS "clang-format not found; formatting targets disabled")
    return()
endif()

file(GLOB_RECURSE OCTREE_FORMAT_FILES
    CONFIGURE_DEPENDS
    "${PROJECT_SOURCE_DIR}/src/*.c"
    "${PROJECT_SOURCE_DIR}/src/*.h"
    "${PROJECT_SOURCE_DIR}/include/*.h"
    "${PROJECT_SOURCE_DIR}/tests/*.c"
    "${PROJECT_SOURCE_DIR}/tests/*.h"
    "${PROJECT_SOURCE_DIR}/benchmarks/*.c"
    "${PROJECT_SOURCE_DIR}/benchmarks/*.h"
    "${PROJECT_SOURCE_DIR}/benchmarks/*.cpp"
)

add_custom_target(format
    COMMAND
        ${OCTREE_CLANG_FORMAT_EXECUTABLE}
        --style=file
        -i
        ${OCTREE_FORMAT_FILES}
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    COMMENT "Formatting octree source files"
    VERBATIM
)

add_custom_target(format-check
    COMMAND
        ${OCTREE_CLANG_FORMAT_EXECUTABLE}
        --style=file
        --dry-run
        --Werror
        ${OCTREE_FORMAT_FILES}
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    COMMENT "Checking octree source formatting"
    VERBATIM
)