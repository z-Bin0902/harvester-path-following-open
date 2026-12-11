#!/bin/sh
set -eu
matlab_root=$1
source_file=$2
output_file=$3
/Library/Developer/CommandLineTools/usr/bin/clang++ -std=c++17 -O3 -bundle \
  -isysroot /Library/Developer/CommandLineTools/SDKs/MacOSX.sdk \
  -DMATLAB_MEXCMD_RELEASE=R2018a -I"$matlab_root/extern/include" "$source_file" \
  -L"$matlab_root/bin/maca64" -lmex -lmx -o "$output_file"
