# sunfish-imu, the sunfisheis GStreamer element and sunfish-pano.
# Native:  make && make check
# Phone:   make CXX=aarch64-linux-gnu-g++ PKG_CONFIG=aarch64-linux-gnu-pkg-config B=build-arm64 check RUN=qemu-aarch64
CXX ?= g++
PKG_CONFIG ?= pkg-config
B ?= build
RUN ?=
CXXFLAGS ?= -O2 -g
WARN = -std=c++17 -Wall -Wextra -Wno-missing-field-initializers -pthread
GST_CFLAGS = $(shell $(PKG_CONFIG) --cflags gstreamer-1.0 gstreamer-video-1.0 gstreamer-allocators-1.0 gstreamer-app-1.0)
GST_LIBS = $(shell $(PKG_CONFIG) --libs gstreamer-1.0 gstreamer-video-1.0 gstreamer-allocators-1.0)
GL_LIBS = -lEGL -lGLESv2 -lgbm
BUILD = $(CXX) $(WARN) $(CXXFLAGS)
JSON = ../../../hdrplus/src
PANO_SRC = pano.cpp eis.cpp $(JSON)/json.cpp
PANO = $(PANO_SRC) pano.hpp eis.hpp $(JSON)/json.h

all: $(B)/sunfish-imu $(B)/libgstsunfisheis.so $(B)/libgstsunfishlive.so $(B)/sunfish-pano $(B)/sunfish-eis-fit
tests: $(B)/test_imu $(B)/test_eis $(B)/test_handheld $(B)/test_live $(B)/test_gst $(B)/test_pano $(B)/test_sweep

$(B):
	mkdir -p $(B)
$(B)/sunfish-imu: sunfish_imu.cpp ssc.cpp ssc.hpp | $(B)
	$(BUILD) -o $@ sunfish_imu.cpp ssc.cpp
$(B)/libgstsunfisheis.so: gsteis.cpp eis.cpp gles.cpp ssc.cpp eis.hpp gles.hpp ssc.hpp cached_memory.hpp | $(B)
	$(BUILD) -fPIC -shared $(GST_CFLAGS) -o $@ gsteis.cpp eis.cpp gles.cpp ssc.cpp $(GST_LIBS) $(GL_LIBS)
LIVE_SRC = $(addprefix $(JSON)/,live_tone.cpp night_finish.cpp night_ae.cpp night_awb.cpp night_motion.cpp night.cpp align.cpp noise.cpp tuning.cpp json.cpp)
$(B)/libgstsunfishlive.so: gstlive.cpp gstgrab.cpp cached_image.hpp cached_memory.hpp $(LIVE_SRC) $(JSON)/live_tone.h $(JSON)/night_finish.h | $(B)
	$(BUILD) -O3 -fno-math-errno -fno-trapping-math -fPIC -shared -fvisibility=hidden -ffunction-sections -Wl,--gc-sections -Wl,--no-undefined -I$(JSON) -I$(JSON)/../include $(GST_CFLAGS) $(shell $(PKG_CONFIG) --cflags gstreamer-gl-1.0) -o $@ gstlive.cpp gstgrab.cpp $(LIVE_SRC) $(GST_LIBS) $(shell $(PKG_CONFIG) --libs gstreamer-gl-1.0) -lEGL
$(B)/sunfish-eis-fit: eis_fit.cpp eis.cpp eis.hpp | $(B)
	$(BUILD) -o $@ eis_fit.cpp eis.cpp
$(B)/sunfish-pano: pano_main.cpp $(PANO) | $(B)
	$(BUILD) -o $@ pano_main.cpp $(PANO_SRC) -ljpeg
$(B)/test_imu: test_imu.cpp ssc.cpp ssc.hpp | $(B)
	$(BUILD) -o $@ test_imu.cpp ssc.cpp
$(B)/test_eis: test_eis.cpp eis.cpp gles.cpp synth.hpp eis.hpp gles.hpp | $(B)
	$(BUILD) -o $@ test_eis.cpp eis.cpp gles.cpp $(GL_LIBS)
$(B)/test_handheld: test_handheld.cpp eis.cpp synth.hpp eis.hpp | $(B)
	$(BUILD) -o $@ test_handheld.cpp eis.cpp
$(B)/test_gst: test_gst.cpp eis.cpp synth.hpp eis.hpp | $(B)
	$(BUILD) $(GST_CFLAGS) -o $@ test_gst.cpp eis.cpp $(GST_LIBS) $(shell $(PKG_CONFIG) --libs gstreamer-app-1.0)
$(B)/test_live: test_live.cpp gsteis.cpp eis.cpp gles.cpp synth.hpp eis.hpp gles.hpp ssc.hpp cached_memory.hpp | $(B)
	$(BUILD) $(GST_CFLAGS) -o $@ test_live.cpp eis.cpp gles.cpp $(GST_LIBS) $(GL_LIBS) $(shell $(PKG_CONFIG) --libs gstreamer-app-1.0)
$(B)/test_%: test_%.cpp pano_synth.hpp $(PANO) | $(B)
	$(BUILD) -o $@ $< $(PANO_SRC) -ljpeg

check: all tests
	cd $(B) && $(RUN) ./test_imu && $(RUN) ./test_eis && $(RUN) ./test_handheld && $(RUN) ./test_live && GST_PLUGIN_PATH=. $(RUN) ./test_gst && $(RUN) ./test_pano && $(RUN) ./test_sweep ./sunfish-pano

clean:
	rm -rf $(B)
.PHONY: all tests check clean
