###############################################################################
 #
 # Copyright (C) 2024 Analog Devices, Inc.
 #
 # Licensed under the Apache License, Version 2.0 (the "License");
 # you may not use this file except in compliance with the License.
 # You may obtain a copy of the License at
 #
 #     http://www.apache.org/licenses/LICENSE-2.0
 #
 # Unless required by applicable law or agreed to in writing, software
 # distributed under the License is distributed on an "AS IS" BASIS,
 # WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 # See the License for the specific language governing permissions and
 # limitations under the License.
 #
 ##############################################################################
# This file can be used to set build configuration
# variables.  These variables are defined in a file called 
# "Makefile" that is located next to this one.

# For instructions on how to use this system, see
# https://analogdevicesinc.github.io/msdk/USERGUIDE/#build-system

# **********************************************************

# Add your config here!

# If you have secure version of MCU, set SBT=1 to generate signed binary
# For more information on how sing process works, see
# https://www.analog.com/en/education/education-library/videos/6313214207112.html
SBT=0

# CFS sets MAXIM_PATH for the active MSDK package. For standalone builds,
# set MAXIM_PATH to the directory containing Libraries/libs.mk.
ifeq ($(wildcard $(subst \,/,$(MAXIM_PATH))/Libraries/libs.mk),)
$(error MSDK not found. Install the msdk package in CFS 2.4 and reload the workspace, or set MAXIM_PATH to the MSDK root)
endif

# Output name: CFS flashes/debugs build/<folder name>.elf
PROJECT = CM4

# Board support package
BOARD = EvKit_V1
PROJ_LIBS += m

# Set this before the SDK selects its peripheral driver output directory.
BUILD_DIR ?= $(CURDIR)/build

