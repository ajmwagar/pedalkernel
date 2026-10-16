RACK_DIR ?= /path/to/Rack-SDK
PEDALKERNEL_ROOT := $(abspath ..)

SOURCES += src/plugin.cpp
DISTRIBUTABLES += res
FLAGS += -I$(PEDALKERNEL_ROOT)/pedalkernel-rack-abi/include
LDFLAGS += $(PEDALKERNEL_ROOT)/target/debug/libpedalkernel_rack_abi.a

include $(RACK_DIR)/plugin.mk

all: res/passive_stage.pedal

res/passive_stage.pedal: $(PEDALKERNEL_ROOT)/pedalkernel-rack-abi/fixtures/passive_stage.pedal
	cp -f "$<" "$@"
