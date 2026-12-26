#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
mkdir -p out
g++ -std=c++17 -O2 -Wall -Wextra -o out/tests tests/test.cpp && ./out/tests
g++ -std=c++17 -O2 -Wall -Wextra -o out/sim src/main.cpp && ./out/sim ${1:-1000} | tee out/results.json
