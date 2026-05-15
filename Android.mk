#
# Copyright 2012 The Android Open Source Project
# Portions copyright 2012-2013, 2015, 2018-2025 NXP
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at:
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#

#Guard this file based on Android API level
ifeq ($(shell expr $(PLATFORM_SDK_VERSION) "<=" 35),1)
ifneq ($(BOARD_HAVE_BLUETOOTH_NXP),)

LOCAL_PATH := $(call my-dir)

BOARD_UART_DOWNLOAD_FW := true
# v2 is for 8887-FP101, and v3 is for other chips.
BOARD_UART_FW_LOADER_VERSION = v3

# libbt-vendor.so
include $(CLEAR_VARS)
ifeq ($(shell expr $(PLATFORM_SDK_VERSION) "<=" 32),1)
BDROID_DIR := $(TOP_DIR)system/bt
else
BDROID_DIR := $(TOP_DIR)packages/modules/Bluetooth/system
endif

LOCAL_C_INCLUDES += \
    $(LOCAL_PATH)/conf/nxp/ \
    $(TOP_DIR)hardware/interfaces/bluetooth/1.0/default

LOCAL_SRC_FILES := \
    bt_vendor_nxp.c \
    fw_loader_io.c \
    hardware_nxp.c
# VHAL_LOG_LEVEL decides maximum log level supported at compile time between 0-5.
LOCAL_CFLAGS += -DVHAL_LOG_LEVEL=5
LOCAL_CFLAGS += -Wsign-compare
ifneq ($(BOARD_UART_DOWNLOAD_FW), false)
LOCAL_CFLAGS += -DUART_DOWNLOAD_FW
ifneq ($(BOARD_UART_FW_LOADER_VERSION), v2)
LOCAL_SRC_FILES += \
    fw_loader_uart.c
else
LOCAL_CFLAGS += -DFW_LOADER_V2
LOCAL_SRC_FILES += \
    fw_loader_uart_v2.c
endif
endif

LOCAL_SHARED_LIBRARIES := \
    libcutils \
    liblog \
    libbase \
    libchrome
LOCAL_MODULE := libbt-vendor
LOCAL_MODULE_TAGS := optional
LOCAL_MODULE_OWNER := nxp
LOCAL_MULTILIB := both
LOCAL_PROPRIETARY_MODULE := true

include $(BUILD_SHARED_LIBRARY)
endif # BOARD_HAVE_BLUETOOTH_NXP
endif
