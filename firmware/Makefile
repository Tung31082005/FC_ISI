##############################################################################
# Build global options
#

# Compiler options here.
ifeq ($(USE_OPT),)
  USE_OPT = -O2 -ggdb -fomit-frame-pointer -falign-functions=16 -fno-math-errno
endif

# C specific options here (added to USE_OPT).
ifeq ($(USE_COPT),)
  USE_COPT = 
endif

# C++ specific options here (added to USE_OPT).
ifeq ($(USE_CPPOPT),)
  USE_CPPOPT = -fno-rtti
endif

# Enable this if you want the linker to remove unused code and data.
ifeq ($(USE_LINK_GC),)
  USE_LINK_GC = yes
endif

# Linker extra options here.
ifeq ($(USE_LDOPT),)
  USE_LDOPT = 
endif

# Enable this if you want link time optimizations (LTO).
ifeq ($(USE_LTO),)
  USE_LTO = yes
endif

# Enable this if you want to see the full log while compiling.
ifeq ($(USE_VERBOSE_COMPILE),)
  USE_VERBOSE_COMPILE = no
endif

# If enabled, this option makes the build process faster by not compiling
# modules not used in the current configuration.
ifeq ($(USE_SMART_BUILD),)
  USE_SMART_BUILD = yes
endif

#
# Architecture or project specific options
#

# Stack size to be allocated to the Cortex-M process stack (8 KB for FatFS).
ifeq ($(USE_PROCESS_STACKSIZE),)
  USE_PROCESS_STACKSIZE = 0x2000
endif

# Stack size to the allocated to the Cortex-M main/exceptions stack (4 KB).
ifeq ($(USE_EXCEPTIONS_STACKSIZE),)
  USE_EXCEPTIONS_STACKSIZE = 0x1000
endif

# Enables the use of FPU (no, softfp, hard).
ifeq ($(USE_FPU),)
  USE_FPU = hard
endif

# FPU-related options.
ifeq ($(USE_FPU_OPT),)
  USE_FPU_OPT = -mfloat-abi=$(USE_FPU) -mfpu=fpv4-sp-d16
endif

#
# Project, target, sources and paths
#

# Define project name here
PROJECT = Pixhawk_ChibiOS

# Target settings.
MCU  = cortex-m4

# Imported source files and paths.
CHIBIOS  := ../chibios
CONFDIR  := ./cfg
BOARDDIR := ./board
BUILDDIR := ./build
DEPDIR   := ./.dep

# Licensing files.
include $(CHIBIOS)/os/license/license.mk
# Startup files.
include $(CHIBIOS)/os/common/startup/ARMCMx/compilers/GCC/mk/startup_stm32f4xx.mk
# HAL-OSAL files.
include $(CHIBIOS)/os/hal/hal.mk
include $(CHIBIOS)/os/hal/ports/STM32/STM32F4xx/platform.mk
include $(BOARDDIR)/board.mk
include $(CHIBIOS)/os/hal/osal/rt-nil/osal.mk
# RTOS files.
include $(CHIBIOS)/os/rt/rt.mk
include $(CHIBIOS)/os/common/ports/ARMv7-M/compilers/GCC/mk/port.mk
# Streams (chprintf)
include $(CHIBIOS)/os/hal/lib/streams/streams.mk
# FatFS files.
include $(CHIBIOS)/os/various/fatfs_bindings/fatfs.mk

# Define linker script file here
LDSCRIPT = ./ld/pixhawk_fmuv3.ld

# C sources
CSRC = $(ALLCSRC) \
       $(wildcard src/*.c) \
       $(wildcard src/math/*.c) \
       $(wildcard src/math/*/*.c) \
       $(wildcard src/filters/*.c) \
       $(wildcard src/drivers/*.c) \
       $(wildcard src/estimation/*.c) \
       $(wildcard src/estimation/*/*.c) \
       $(wildcard src/control/*.c) \
       $(wildcard src/control/*/*.c) \
       $(wildcard src/safety/*.c) \
       $(wildcard src/comms/*.c) \
       $(wildcard src/comms/*/*.c)

# C++ sources
CPPSRC = $(ALLCPPSRC) \
         $(wildcard src/*.cpp) \
         $(wildcard src/math/*.cpp) \
         $(wildcard src/math/*/*.cpp) \
         $(wildcard src/filters/*.cpp) \
         $(wildcard src/drivers/*.cpp) \
         $(wildcard src/estimation/*.cpp) \
         $(wildcard src/estimation/*/*.cpp) \
         $(wildcard src/control/*.cpp) \
         $(wildcard src/control/*/*.cpp) \
         $(wildcard src/safety/*.cpp) \
         $(wildcard src/comms/*.cpp) \
         $(wildcard src/comms/*/*.cpp)

# List ASM source files here.
ASMSRC = $(ALLASMSRC)

# List ASM with preprocessor source files here.
ASMXSRC = $(ALLXASMSRC)

# Inclusion directories.
INCDIR = $(CONFDIR) $(ALLINC) \
         ./src \
         ./src/math \
         ./src/filters \
         ./src/drivers \
         ./src/estimation \
         ./src/estimation/ahrs \
         ./src/estimation/altitude \
         ./src/estimation/position \
         ./src/control \
         ./src/control/attitude \
         ./src/control/altitude \
         ./src/control/position \
         ./src/control/mixer \
         ./src/control/navigation \
         ./src/safety \
         ./src/comms \
         ./src/comms/mavlink

# Define C warning options here.
CWARN = -Wall -Wextra -Wundef -Wstrict-prototypes -Wdouble-promotion

# Define C++ warning options here.
CPPWARN = -Wall -Wextra -Wundef

#
# Start of user section
#
UDEFS = -DCHPRINTF_USE_FLOAT=1
# `make BOOT_TRACE=1` (after `make clean`): LED boot-stage diagnostics, IWDG disabled.
ifeq ($(BOOT_TRACE),1)
  UDEFS += -DBOOT_TRACE=1
endif
UADEFS =
UINCDIR = ../shared
ULIBDIR =
ULIBS = -lm

#
# Common rules
#
RULESPATH = $(CHIBIOS)/os/common/startup/ARMCMx/compilers/GCC/mk
include $(RULESPATH)/arm-none-eabi.mk
include $(RULESPATH)/rules.mk
