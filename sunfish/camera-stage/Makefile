# Test scenes for the camera app, see README.md. Never installed.
CXX ?= g++
PKG_CONFIG ?= pkg-config
B ?= build
V = ../camera-video
GST = gstreamer-1.0 gstreamer-video-1.0 gstreamer-allocators-1.0 gstreamer-gl-1.0
BUILD = $(CXX) -std=c++17 -O3 -fno-math-errno -Wall -Wextra -Wno-missing-field-initializers -pthread

all: $(B)/stage-burst $(B)/stage-person $(B)/stage-imu $(B)/libgststagecam.so $(B)/stage-film
$(B):
	mkdir -p $(B)
$(B)/stage-person: person.cpp person.hpp stage.hpp $(V)/pano.cpp $(V)/eis.cpp | $(B)
	$(BUILD) -o $@ person.cpp $(V)/pano.cpp $(V)/eis.cpp ../../../hdrplus/src/json.cpp -ljpeg
$(B)/stage-imu: imu.cpp stage.hpp $(V)/eis.cpp | $(B)
	$(BUILD) -o $@ imu.cpp $(V)/eis.cpp
$(B)/libgststagecam.so: gststage.cpp scene.hpp stage.hpp $(V)/cached_image.hpp $(V)/eis.cpp | $(B)
	$(BUILD) -fPIC -shared -fvisibility=hidden -ffunction-sections -fdata-sections -Wl,--gc-sections -Wl,--no-undefined -I../../../hdrplus/include -I../../../hdrplus/src \
	    $(shell $(PKG_CONFIG) --cflags $(GST)) -o $@ gststage.cpp $(V)/eis.cpp ../../../hdrplus/src/live_tone.cpp ../../../hdrplus/src/json.cpp $(shell $(PKG_CONFIG) --libs $(GST)) -lEGL -lGLESv2
$(B)/stage-film: film.cpp person.hpp scene.hpp stage.hpp $(V)/pano.cpp $(V)/eis.cpp | $(B)
	$(BUILD) -o $@ film.cpp $(V)/pano.cpp $(V)/eis.cpp ../../../hdrplus/src/json.cpp -ljpeg
SHOT = ../../../hdrplus
# HDRPLUS: a build folder of hdrplus/
$(B)/stage-burst: burst.cpp paint.hpp person.hpp scene.hpp stage.hpp $(V)/pano.cpp $(V)/eis.cpp $(HDRPLUS)/libhdrplus.a | $(B)
	$(BUILD) -I$(SHOT)/include -I$(SHOT)/src -o $@ burst.cpp $(V)/pano.cpp $(V)/eis.cpp $(HDRPLUS)/libhdrplus.a -ljpeg
$(B)/stage-meter: meter.cpp $(HDRPLUS)/libhdrplus.a | $(B)
	$(BUILD) -I$(SHOT)/include -I$(SHOT)/src -o $@ meter.cpp $(HDRPLUS)/libhdrplus.a -ljpeg
$(B)/stage-flows: flows.cpp stage.hpp $(V)/eis.cpp $(HDRPLUS)/libhdrplus.a | $(B)
	$(BUILD) -I$(SHOT)/include -I$(SHOT)/src -o $@ flows.cpp $(V)/eis.cpp $(HDRPLUS)/libhdrplus.a
.PHONY: all
