# Laptop build of the UKF tool (not part of the PROS build). From the project root: make -C tools
CXX ?= clang++
ROOT := ..
SRC := ukf_tool.cpp $(ROOT)/src/lib/localization/ukf.cpp $(ROOT)/src/lib/localization/localizer.cpp
HDR := $(wildcard $(ROOT)/include/localization/*.hpp)

ukf_tool: $(SRC) $(HDR)
	$(CXX) -std=c++17 -O2 -Wall -Wextra -Wno-missing-field-initializers -I $(ROOT)/include $(SRC) -o $@

clean:
	rm -f ukf_tool

.PHONY: clean
