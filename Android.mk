LOCAL_PATH := $(call my-dir)

include $(CLEAR_VARS)
LOCAL_MODULE := delirium
LOCAL_SRC_FILES := deps/odpp/target/aarch64-linux-android/release/libdelirium_physics.a
include $(PREBUILT_STATIC_LIBRARY)

include $(CLEAR_VARS)
LOCAL_MODULE := Newdoll
LOCAL_SRC_FILES := main.cpp mod/logger.cpp mod/config.cpp
LOCAL_C_INCLUDES := $(LOCAL_PATH) $(LOCAL_PATH)/deps/aml-psdk $(LOCAL_PATH)/deps/odpp/crates/delirium-sdk/include
LOCAL_CPPFLAGS += -std=c++17 -Wall -Wextra -fvisibility=hidden
LOCAL_CXXFLAGS += -O2 -DNDEBUG
LOCAL_STATIC_LIBRARIES := delirium
LOCAL_LDFLAGS += -Wl,--exclude-libs,ALL
LOCAL_LDLIBS += -llog -ldl -lm
include $(BUILD_SHARED_LIBRARY)
