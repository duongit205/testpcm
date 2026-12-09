THEOS_PACKAGE_SCHEME = roothide
ARCHS = arm64 arm64e
TARGET := iphone:clang:latest:16.0

include $(THEOS)/makefiles/common.mk

APPLICATION_NAME = DuongLink

DuongLink_FILES = main.m AppDelegate.m
DuongLink_FRAMEWORKS = UIKit Foundation
DuongLink_CFLAGS = -fobjc-arc -Os -fvisibility=hidden -Wall
DuongLink_LDFLAGS = -Wl,-dead_strip

include $(THEOS_MAKE_PATH)/application.mk
