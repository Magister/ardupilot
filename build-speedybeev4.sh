#!/bin/bash

set -e

./waf configure --board speedybeef4v4 --extra-hwdef=speedybee_f405v4_extra.dat
./waf copter
cp build/speedybeef4v4/bin/arducopter.apj /mnt/c/Users/misha/Desktop/arducopter-speedybeef405v4.apj
