LOCAL_PATH := $(call my-dir)

include $(CLEAR_VARS)
LOCAL_MODULE := Newdoll
LOCAL_SRC_FILES := main.cpp src/active_ragdoll.cpp src/skeleton_bridge.cpp src/gta_sa_skeleton_probe.cpp src/delirium_bridge.cpp src/embedded_delirium.S mod/logger.cpp mod/config.cpp
LOCAL_C_INCLUDES := $(LOCAL_PATH) $(LOCAL_PATH)/deps/aml-psdk
LOCAL_CPPFLAGS += -std=c++17 -Wall -Wextra -Wpedantic -fvisibility=hidden
LOCAL_CXXFLAGS += -O2 -DNDEBUG
LOCAL_LDLIBS += -llog -ldl
include $(BUILD_SHARED_LIBRARY)
