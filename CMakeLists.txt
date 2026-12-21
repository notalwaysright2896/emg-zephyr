cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(emg_zephyr)

target_sources(app PRIVATE src/main.c src/rf_model.c src/dsp.c src/ble.c src/imu.c)
