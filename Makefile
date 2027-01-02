CARGO ?= cargo
CC ?= gcc
CXX ?= g++
JAVA_HOME ?= $(dir $(realpath $(shell command -v javac 2>/dev/null)))/..
PYTHON ?= python3
LUA_INC ?= /usr/include/lua5.4
LUA_BIN ?= lua
NDK ?= $(ANDROID_NDK_HOME)

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
SHLIB_EXT := dylib
RPATH_ORIGIN := @loader_path
else
SHLIB_EXT := so
RPATH_ORIGIN := $$ORIGIN
endif

.PHONY: all core test test-rust c cpp python java lua android bench

all: core

core:
	$(CARGO) build --release
	mkdir -p build/lib build/bin
	cp target/release/librime.$(SHLIB_EXT) build/lib/

test: test-rust c cpp python java lua
	./build/bin/bounce
	./build/bin/capsule_demo
	./build/bin/demo_cpp

test-rust:
	$(CARGO) test --release

c: core
	$(CC) -O2 -Wall -Wextra -Iinclude examples/c/bounce.c -Lbuild/lib -lrime -lm -Wl,-rpath,'$(RPATH_ORIGIN)/../lib' -o build/bin/bounce
	$(CC) -O2 -Wall -Wextra -Iinclude examples/c/bench.c -Lbuild/lib -lrime -lm -Wl,-rpath,'$(RPATH_ORIGIN)/../lib' -o build/bin/bench
	$(CC) -O2 -Wall -Wextra -Iinclude examples/c/capsule_demo.c -Lbuild/lib -lrime -lm -Wl,-rpath,'$(RPATH_ORIGIN)/../lib' -o build/bin/capsule_demo

bench: c
	./build/bin/bench

cpp: core
	$(CXX) -O2 -std=c++17 -Wall -Wextra -Iinclude examples/cpp/demo.cpp -Lbuild/lib -lrime -Wl,-rpath,'$(RPATH_ORIGIN)/../lib' -o build/bin/demo_cpp

python: core
	LD_LIBRARY_PATH=target/release $(PYTHON) bindings/python/example_bounce.py

java: core
	mkdir -p build/java-classes build/lib
	$(CXX) -O2 -fPIC -shared -std=c++17 -I"$(JAVA_HOME)/include" -I"$(JAVA_HOME)/include/linux" -Iinclude bindings/java/native/rime_jni.cpp -Wl,--whole-archive target/release/librime.a -Wl,--no-whole-archive -lpthread -ldl -lm -o build/lib/librime_jni.so
	javac -d build/java-classes $$(find bindings/java/src -name '*.java') bindings/java/test/RimeDemo.java
	java -Djava.library.path=build/lib -cp build/java-classes RimeDemo

lua: core
	mkdir -p build/lua
	cp build/lib/librime.$(SHLIB_EXT) build/lua/
	$(CC) -O2 -fPIC -shared -I$(LUA_INC) -Iinclude bindings/lua/rime_lua.c -Lbuild/lua -lrime -Wl,-rpath,'$(RPATH_ORIGIN)' -o build/lua/rime.so
	LUA_CPATH="build/lua/?.so" $(LUA_BIN) bindings/lua/example_bounce.lua
	LUA_CPATH="build/lua/?.so" $(LUA_BIN) bindings/lua/example_v9.lua
	LUA_CPATH="build/lua/?.so" $(LUA_BIN) bindings/lua/example_v10.lua

android:
	@test -n "$(NDK)" || (echo "ANDROID_NDK_HOME is not set" && exit 1)
	CARGO_TARGET_AARCH64_LINUX_ANDROID_LINKER=$(NDK)/toolchains/llvm/prebuilt/linux-x86_64/bin/aarch64-linux-android24-clang $(CARGO) build --release --lib --target aarch64-linux-android
	CARGO_TARGET_X86_64_LINUX_ANDROID_LINKER=$(NDK)/toolchains/llvm/prebuilt/linux-x86_64/bin/x86_64-linux-android24-clang $(CARGO) build --release --lib --target x86_64-linux-android
	mkdir -p build/android/arm64-v8a build/android/x86_64
	$(NDK)/toolchains/llvm/prebuilt/linux-x86_64/bin/aarch64-linux-android24-clang++ -O2 -fPIC -shared -std=c++17 -static-libstdc++ -Iinclude bindings/java/native/rime_jni.cpp -Wl,--whole-archive target/aarch64-linux-android/release/librime.a -Wl,--no-whole-archive -Wl,--exclude-libs,ALL -Wl,-s -llog -ldl -lm -o build/android/arm64-v8a/librime_jni.so
	$(NDK)/toolchains/llvm/prebuilt/linux-x86_64/bin/x86_64-linux-android24-clang++ -O2 -fPIC -shared -std=c++17 -static-libstdc++ -Iinclude bindings/java/native/rime_jni.cpp -Wl,--whole-archive target/x86_64-linux-android/release/librime.a -Wl,--no-whole-archive -Wl,--exclude-libs,ALL -Wl,-s -llog -ldl -lm -o build/android/x86_64/librime_jni.so
