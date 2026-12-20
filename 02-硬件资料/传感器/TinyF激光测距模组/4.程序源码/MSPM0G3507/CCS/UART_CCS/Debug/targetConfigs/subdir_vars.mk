################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Add inputs and outputs from these tool invocations to the build variables 
SYSCFG_SRCS += \
../targetConfigs/empty.syscfg 

C_SRCS += \
./syscfg/ti_msp_dl_config.c \
C:/ti/mspm0_sdk_2_09_00_01/source/ti/devices/msp/m0p/startup_system_files/ticlang/startup_mspm0g350x_ticlang.c \
../targetConfigs/ti_msp_dl_config.c 

GEN_CMDS += \
./syscfg/device_linker.cmd 

GEN_FILES += \
./syscfg/device_linker.cmd \
./syscfg/device.opt \
./syscfg/ti_msp_dl_config.c 

GEN_MISC_DIRS += \
./syscfg 

C_DEPS += \
./syscfg/ti_msp_dl_config.d \
./startup_mspm0g350x_ticlang.d \
./targetConfigs/ti_msp_dl_config.d 

GEN_OPTS += \
./syscfg/device.opt 

OBJS += \
./syscfg/ti_msp_dl_config.o \
./targetConfigs/startup_mspm0g350x_ticlang.o \
./targetConfigs/ti_msp_dl_config.o 

GEN_MISC_FILES += \
./syscfg/device.cmd.genlibs \
./syscfg/ti_msp_dl_config.h 

GEN_MISC_DIRS__QUOTED += \
"syscfg" 

OBJS__QUOTED += \
"syscfg\ti_msp_dl_config.o" \
"targetConfigs\startup_mspm0g350x_ticlang.o" \
"targetConfigs\ti_msp_dl_config.o" 

GEN_MISC_FILES__QUOTED += \
"syscfg\device.cmd.genlibs" \
"syscfg\ti_msp_dl_config.h" 

C_DEPS__QUOTED += \
"syscfg\ti_msp_dl_config.d" \
"startup_mspm0g350x_ticlang.d" \
"targetConfigs\ti_msp_dl_config.d" 

GEN_FILES__QUOTED += \
"syscfg\device_linker.cmd" \
"syscfg\device.opt" \
"syscfg\ti_msp_dl_config.c" 

SYSCFG_SRCS__QUOTED += \
"../targetConfigs/empty.syscfg" 

C_SRCS__QUOTED += \
"./syscfg/ti_msp_dl_config.c" \
"C:/ti/mspm0_sdk_2_09_00_01/source/ti/devices/msp/m0p/startup_system_files/ticlang/startup_mspm0g350x_ticlang.c" \
"../targetConfigs/ti_msp_dl_config.c" 


