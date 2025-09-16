#!/bin/bash

set -e

./waf configure --board speedybeef4v3 --extra-hwdef=speedybee_f405v3_extra.dat
./waf copter
cp build/speedybeef4v3/bin/arducopter.apj /mnt/c/Users/misha/Desktop/arducopter-speedybeef405v3.apj
