#!/usr/bin/env bash
# Compile an Arduino sketch (.ino) for Arduino Mega 2560 with avr-gcc + ArduinoCore-avr.
# Usage: avr_build.sh <sketch.ino> <out_dir>
set -euo pipefail
INO="$1"; OUT="$2"
CORE=${CORE:-$HOME/ArduinoCore-avr}
mkdir -p "$OUT/core"
MCU=atmega2560
FLAGS="-mmcu=$MCU -DF_CPU=16000000L -DARDUINO=10819 -DARDUINO_AVR_MEGA2560 -DARDUINO_ARCH_AVR -Os -Wall -ffunction-sections -fdata-sections"
INC="-I$CORE/cores/arduino -I$CORE/variants/mega"

# core objects (build once)
if [ ! -f "$OUT/core/core.a" ]; then
  for f in "$CORE"/cores/arduino/*.c; do avr-gcc $FLAGS -std=gnu11 $INC -c "$f" -o "$OUT/core/$(basename "$f").o"; done
  for f in "$CORE"/cores/arduino/*.cpp; do avr-g++ $FLAGS -std=gnu++11 -fno-exceptions -fno-threadsafe-statics $INC -c "$f" -o "$OUT/core/$(basename "$f").o"; done
  for f in "$CORE"/cores/arduino/*.S; do [ -e "$f" ] && avr-gcc $FLAGS -x assembler-with-cpp $INC -c "$f" -o "$OUT/core/$(basename "$f").o"; done
  avr-gcc-ar rcs "$OUT/core/core.a" "$OUT"/core/*.o
fi

# sketch: .ino -> .cpp with auto prototypes (like the Arduino builder)
SK="$OUT/sketch.cpp"
python3 - "$INO" "$SK" <<'EOF'
import re, sys
src = open(sys.argv[1], encoding="utf-8").read()
code = re.sub(r"//[^\n]*|/\*.*?\*/", "", src, flags=re.S)
protos = []
for m in re.finditer(r"^\s*((?:unsigned\s+|static\s+|const\s+)*[A-Za-z_][\w:<>]*[\s\*&]+)([A-Za-z_]\w*)\s*\(([^;{)]*)\)\s*\{", code, flags=re.M):
    ret, name, args = m.group(1).strip(), m.group(2), m.group(3).strip()
    if name in ("if", "for", "while", "switch", "setup", "loop"):
        continue
    protos.append(f"{ret} {name}({args});")
    if "=" in args:
        stripped = re.sub(r"\s*=\s*[^,]+", "", args)
        src = re.sub(r"(\b" + re.escape(name) + r"\s*\()" + re.escape(args) + r"(\)\s*\{)", lambda mm: mm.group(1) + stripped + mm.group(2), src, count=1)
head = "#include <Arduino.h>\n" + "\n".join(dict.fromkeys(protos)) + "\n#line 1\n"
open(sys.argv[2], "w", encoding="utf-8").write(head + src)
EOF
avr-g++ $FLAGS -std=gnu++11 -fno-exceptions -fno-threadsafe-statics $INC -c "$SK" -o "$OUT/sketch.o" 2> "$OUT/compile.log" || { cat "$OUT/compile.log"; exit 1; }
avr-gcc -mmcu=$MCU -Os -Wl,--gc-sections "$OUT/sketch.o" "$OUT/core/core.a" -lm -o "$OUT/sketch.elf"
grep -i "warning" "$OUT/compile.log" | grep -v "core" || true
avr-size -C --mcu=$MCU "$OUT/sketch.elf" | grep -E "Program|Data"
