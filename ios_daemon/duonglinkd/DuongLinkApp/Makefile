THEOS_PACKAGE_SCHEME = roothide
ARCHS = arm64 arm64e
TARGET := iphone:clang:latest:16.0

include $(THEOS)/makefiles/common.mk

APPLICATION_NAME = DuongLink

DuongLink_FILES = main.m AppDelegate.m
DuongLink_FRAMEWORKS = UIKit Foundation
DuongLink_CFLAGS = -fobjc-arc -O2 -Wall

include $(THEOS_MAKE_PATH)/application.mk
