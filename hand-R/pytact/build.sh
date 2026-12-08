#!/bin/bash

gcc -W -Wall -shared -o eio.so eio.c -fPIC -I/usr/local/include/dynamixel_sdk -ldxl_x64_c
