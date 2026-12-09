THEOS_PACKAGE_SCHEME = roothide
ARCHS = arm64 arm64e
TARGET := iphone:clang:latest:16.0

include $(THEOS)/makefiles/common.mk

TOOL_NAME = duonglinkd

duonglinkd_FILES = main.m
duonglinkd_CFLAGS = -fobjc-arc -O3 -fvisibility=hidden -Wall
duonglinkd_LDFLAGS = -Wl,-dead_strip
duonglinkd_FRAMEWORKS = Foundation CoreFoundation
duonglinkd_CODESIGN_FLAGS = -Sentitlements.plist

SUBPROJECTS += DuongLinkApp

include $(THEOS_MAKE_PATH)/tool.mk
include $(THEOS_MAKE_PATH)/aggregate.mk
