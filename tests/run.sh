#!/usr/bin/env bash
# Compiles the sketch for the ATmega2560 and runs the tests in simavr.
# Usage: tests/run.sh SKETCH [-Os | -O0]      (-O0 is what Proteus uses)
# Needs: gcc gcc-avr avr-libc libsimavr-dev libelf-dev git
set -euo pipefail
NAME="$(basename "${1:?name of the sketch folder, for example plab3_i2c_traffic_lights}")"
OPT="${2:--Os}"
HERE="$(cd "$(dirname "$0")" && pwd)"
SKETCH="$(dirname "$HERE")/$NAME"
CORE="${ARDUINO_AVR:-$HOME/.cache/ArduinoCore-avr}"
[ -d "$CORE/cores/arduino" ] || git clone -q --depth 1 https://github.com/arduino/ArduinoCore-avr "$CORE"
B="$(mktemp -d)"; trap 'rm -rf "$B"' EXIT

FLAGS=(-mmcu=atmega2560 -DF_CPU=16000000L -DARDUINO=10819 -DARDUINO_AVR_MEGA2560 -DARDUINO_ARCH_AVR
       -ffunction-sections -fdata-sections -I"$CORE/cores/arduino" -I"$CORE/variants/mega")
CXX=(-std=gnu++11 -fpermissive -fno-exceptions -fno-threadsafe-statics)

# Arduino core as a library (always -Os), then the sketch with the chosen level
( cd "$B"
  avr-gcc "${FLAGS[@]}" -Os -w -c "$CORE"/cores/arduino/*.c
  avr-gcc "${FLAGS[@]}" -Os -w -x assembler-with-cpp -c "$CORE"/cores/arduino/*.S
  avr-g++ "${FLAGS[@]}" "${CXX[@]}" -Os -w -c "$CORE"/cores/arduino/*.cpp
  avr-ar rcs core.a *.o && rm -f *.o )
for f in "$SKETCH"/*.ino; do
  { echo '#include <Arduino.h>'; echo "#line 1 \"$(basename "$f")\""; cat "$f"; } > "$B/sketch_ino.cpp"
done
avr-g++ "${FLAGS[@]}" "${CXX[@]}" "$OPT" -Wall -I"$SKETCH" -c "$B/sketch_ino.cpp" -o "$B/sketch.o"
OBJ=()
for f in "$SKETCH"/*.cpp; do
  [ -e "$f" ] || continue
  avr-g++ "${FLAGS[@]}" "${CXX[@]}" "$OPT" -Wall -I"$SKETCH" -c "$f" -o "$B/s_$(basename "$f").o"
  OBJ+=("$B/s_$(basename "$f").o")
done
avr-gcc -mmcu=atmega2560 "$OPT" -Wl,--gc-sections "$B/sketch.o" ${OBJ[@]+"${OBJ[@]}"} \
  "$B/core.a" -lm -o "$B/sketch.elf"
avr-size "$B/sketch.elf"

gcc -O2 -w -o "$B/test" "$HERE/$NAME.c" -lsimavr -lelf
echo "== $NAME ($OPT)"
"$B/test" "$B/sketch.elf"
