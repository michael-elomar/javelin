cmake_minimum_required(VERSION 3.5)
project(javelin LANGUAGES C CXX)

set(CMAKE_C_STANDARD 23)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)
# The telemetry worker uses the platform's C++ threading support.
find_package(Threads REQUIRED)
find_package(Protobuf REQUIRED)

set(SRC_FILES
	src/main.cpp
	src/actuator.cpp
	src/logger.cpp
	src/model.cpp
	src/sensor.cpp
	src/world.cpp
)

set(INCLUDE
	include
	src
)

add_subdirectory(proto)
get_property(PROTO_CC_HEADERS GLOBAL PROPERTY PROTO_CC_HEADERS)
list(APPEND INCLUDE ${PROTO_CC_HEADERS})

add_executable(${PROJECT_NAME} ${SRC_FILES})
target_include_directories(${PROJECT_NAME} PUBLIC $<BUILD_INTERFACE:${INCLUDE}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
	# Let CMake select the thread flags required by this toolchain.
	Threads::Threads
	Eigen3::Eigen
	${PROJECT_NAME}-pb-cc
	protobuf::libprotobuf
	nexus
	neutron
)

#======== Install Support ========#

set(INSTALL_TARGETS
	${PROJECT_NAME}
)

install(TARGETS ${INSTALL_TARGETS}
    EXPORT ${PROJECT_NAME}Targets
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
	RUNTIME DESTINATION bin)

# Expose the integration checks through CTest without requiring Python for
# deployment.
include(CTest)
if(BUILD_TESTING)
	# Only register the driver on hosts that can run it.
	find_program(JAVELIN_PYTHON python3)
	if(JAVELIN_PYTHON)
		# Test the executable from this build, including
		# multi-configuration builds.
		add_test(NAME timing COMMAND ${JAVELIN_PYTHON}
			${CMAKE_CURRENT_SOURCE_DIR}/tests/timing.py $<TARGET_FILE:javelin>)
		# Bound the wait if either end of the FIFO handshake stalls.
		set_tests_properties(timing PROPERTIES TIMEOUT 15)
	endif()
endif()
