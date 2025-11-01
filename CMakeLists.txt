# --------------------------------------------------------------------------
# Dependencies
# --------------------------------------------------------------------------

find_package(yat CONFIG REQUIRED)
find_package(atmcd CONFIG REQUIRED)

# --------------------------------------------------------------------------
# Collect sources and includes
# --------------------------------------------------------------------------

file(GLOB_RECURSE sources src/*.cpp)
set(includedirs
    include/
)

# --------------------------------------------------------------------------
# Target
# --------------------------------------------------------------------------

add_library(limaandor ${sources})

target_include_directories(limaandor
    PUBLIC 
        ${includedirs}
)

target_link_libraries(limaandor 
    PUBLIC
        limacore
        yat::yat
        atmcd::atmcd
)

limatools_set_library_soversion(limaandor "VERSION")

# --------------------------------------------------------------------------
# Compile definitions
# --------------------------------------------------------------------------

file(READ "${CMAKE_CURRENT_SOURCE_DIR}/VERSION" ANDOR_VERSION_RAW)
string(STRIP "${ANDOR_VERSION_RAW}" ANDOR_VERSION)

target_compile_definitions(limaandor
    PUBLIC
        ANDOR_NAME=Andor
        ANDOR_VERSION=${ANDOR_VERSION}
        ANDOR_ENABLED
)

message(STATUS "Camera enabled: Andor ${ANDOR_VERSION}")

# Windows DLL export
if (WIN32 AND BUILD_SHARED_LIBS)
    target_compile_definitions(limaandor
        PRIVATE
            LIBANDOR_EXPORTS
    )
endif()

# --------------------------------------------------------------------------
# Install
# --------------------------------------------------------------------------

install(
    TARGETS limaandor 
    LIBRARY DESTINATION lib
)
