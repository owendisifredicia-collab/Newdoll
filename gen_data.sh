#!/bin/sh
set -e
d="$1/SDK/build-kit/data/arena"
{
  printf 'static const char kNumbers[] = R"NM(\n'; cat "$d/numbers-1096.txt"; printf ')NM";\n'
  printf 'static const char kCharacter[] = R"NM('; cat "$d/character.json"; printf ')NM";\n'
} > src/nm_data.h
