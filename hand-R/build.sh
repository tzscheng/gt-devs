#!/bin/bash

gcc -W -Wall -o drvchk drvchk.c -lpthread

gcc -W -Wall -o runner runner.c -lm -I/usr/local/include/dynamixel_sdk -ldxl_x64_c

# push-test: test/build.sh, eio.so: pytact/build.sh
