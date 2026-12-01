THEOS_PACKAGE_SCHEME = roothide
ARCHS = arm64 arm64e
TARGET := iphone:clang:latest:16.0

include $(THEOS)/makefiles/common.mk

TOOL_NAME = duonglinkd

duonglinkd_FILES = main.m
duonglinkd_CFLAGS = -fobjc-arc -O3 -Wall
duonglinkd_FRAMEWORKS = Foundation CoreFoundation CoreVideo CoreMedia VideoToolbox
duonglinkd_CODESIGN_FLAGS = -Sentitlements.plist

include $(THEOS_MAKE_PATH)/tool.mk
