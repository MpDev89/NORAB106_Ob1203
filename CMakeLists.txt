# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(NORAB106_Ob1203)

zephyr_include_directories(inc/peripherals)        #Add this line
zephyr_include_directories(inc/ob1203_bio)        #Add this line

target_sources(app PRIVATE src/main.c)
target_sources(app PRIVATE src/peripherals/gpio_abstract.c)  #Add this line
target_sources(app PRIVATE src/peripherals/i2c_comm.c)  #Add this line
target_sources(app PRIVATE src/peripherals/ob1203_drv.c)  #Add this line
target_sources(app PRIVATE src/peripherals/peripheral.c)  #Add this line
target_sources(app PRIVATE src/ob1203_bio/oximeter.c)  #Add this line
target_sources(app PRIVATE src/ob1203_bio/kalman.c)  #Add this line
target_sources(app PRIVATE src/ob1203_bio/OB1203.c)  #Add this line
target_sources(app PRIVATE src/ob1203_bio/SAVGOL.c)  #Add this line
target_sources(app PRIVATE src/ob1203_bio/SPO2.c)  #Add this line
