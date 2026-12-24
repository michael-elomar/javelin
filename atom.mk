LOCAL_PATH := $(call my-dir)

include $(CLEAR_VARS)

LOCAL_MODULE := javelin
LOCAL_CATEGORY_PATH := bin
LOCAL_DESCRIPTION := Physics Simulation for drones

LOCAL_LIBRARIES := \
	eigen \
	libnexus \
	libneutron

LOCAL_C_INCLUDES := \
	$(LOCAL_PATH)/include

LOCAL_CMAKE_CONFIGURE_ARGS := \
	-DBUILD_EXAMPLES=ON

LOCAL_CMAKE_CONFIGURE_ENV +=\
	BUILD_TYPE=Debug \
	VERSION=1.0.0

include $(BUILD_CMAKE)
