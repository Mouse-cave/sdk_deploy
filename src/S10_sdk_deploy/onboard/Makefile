# Run in a clean ROS 2 Jazzy shell. The parent make and the CMake sub-make
# share a single GNU Make jobserver. A nested -j would oversubscribe the board.
recipe := $(abspath $(firstword $(MAKEFILE_LIST)))
here := $(dir $(recipe))
sdk := $(abspath $(here)/..)
workspace := $(abspath $(sdk)/../..)
core := $(workspace)/build/s10_onboard/core
cmake_dir := $(workspace)/build/s10_onboard/middleware
prefix := $(workspace)/install/s10_onboard
binary := $(prefix)/lib/s10_sdk_deploy/rl_deploy

ifneq ($(ROS_DISTRO),jazzy)
$(error Source the ROS 2 Jazzy setup file before building)
endif
ifneq ($(shell uname -m),aarch64)
$(error This recipe targets native Linux aarch64. For other platforms use colcon)
endif
ifneq ($(words $(workspace)),1)
$(error Use a workspace path without spaces)
endif

cxx := aarch64-linux-gnu-g++
includes := $(addprefix -I$(sdk)/,include/types include/utils interface/robot \
  interface/user_command interface/network state_machine run_policy \
  third_party/eigen third_party/gamepad/include third_party/onnxruntime/arm/include)
# Match the SDK's original Release, language, PIC and diagnostic options.
opts := -O3 -DNDEBUG -std=gnu++17 -w -fPIC -DS10_ONBOARD_RCL -MD -MP
objects := $(addprefix $(core)/,input.o state.o policy.o gains.o)

.PHONY: all transport
.DELETE_ON_ERROR:
all: transport $(objects)
	+$(MAKE) -C $(cmake_dir) rl_deploy
	cmake --install $(cmake_dir)
	@cmp -s $(cmake_dir)/rl_deploy $(binary) || { \
	  install -D -m 755 $(cmake_dir)/rl_deploy $(binary).new && \
	  mv -f $(binary).new $(binary); }

$(cmake_dir)/Makefile: $(here)CMakeLists.txt $(recipe) $(sdk)/../drdds/CMakeLists.txt
	cmake -S $(here) -B $(cmake_dir) -G "Unix Makefiles" \
	  -DBUILD_PLATFORM=arm -DCORE=$(core) -DCMAKE_INSTALL_PREFIX=$(prefix)

transport: $(cmake_dir)/Makefile
	+$(MAKE) -C $(cmake_dir) transport

$(core):
	mkdir -p $@
	touch $@/../COLCON_IGNORE

compile = $(cxx) $(opts) $(includes) -c $< -o $@
$(core)/input.o: $(sdk)/interface/robot/input.cpp $(recipe) | $(core)
	$(compile)
$(core)/state.o: $(here)state.cpp $(recipe) | $(core)
	$(compile)
$(core)/policy.o: $(sdk)/run_policy/s10_policy.cpp $(recipe) | $(core)
	$(compile)
$(core)/gains.o: $(sdk)/run_policy/s10_gains.cpp $(recipe) | $(core)
	$(compile)

-include $(objects:.o=.d)
