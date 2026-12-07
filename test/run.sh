#!/bin/sh
# Builds and runs the host unit tests for components/wmbus.
# Run from the repository root, e.g. inside the espressif/idf image:
#   docker run --rm -v "$PWD:/project" -w /project espressif/idf:v5.5.2 sh test/run.sh
set -e
mkdir -p build-test
gcc -std=c11 -Wall -Wextra -Werror -Icomponents/wmbus/include \
  components/wmbus/wmbus_frame.c test/test_wmbus.c -o build-test/test_wmbus
./build-test/test_wmbus
