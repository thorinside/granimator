PLUGIN_NAME = granimator
SOURCES = granimator.cpp

UNAME_S := $(shell uname -s)
TARGET ?= hardware
ARM_CXX ?= arm-none-eabi-g++
ARM_NM ?= arm-none-eabi-nm
ARM_READELF ?= arm-none-eabi-readelf
ARM_SIZE ?= arm-none-eabi-size

ifeq ($(UNAME_S),Darwin)
    HOST_CC ?= clang
    HOST_CXX ?= clang++
else
    HOST_CC ?= gcc
    HOST_CXX ?= g++
endif

BUILD_DIR = build
OUTPUT_DIR = plugins
HARNESS_BIN = $(BUILD_DIR)/$(PLUGIN_NAME)_harness
KIT_BIN = $(BUILD_DIR)/$(PLUGIN_NAME)_kit
HARNESS_SOURCES = $(SOURCES) tests/harness.cpp
KIT_SOURCES = $(SOURCES) tests/listening_kit.cpp
HARNESS_C_SOURCES = tests/nt_host_globals.c
KIT_OUT_DIR ?= out/listening_kit
KIT_SEED ?= 0x524D4B54

ifeq ($(TARGET),hardware)
    CXX = $(ARM_CXX)
    CFLAGS = -std=c++11 \
             -mcpu=cortex-m7 \
             -mfpu=fpv5-d16 \
             -mfloat-abi=hard \
             -mthumb \
             -Os \
             -fPIC \
             -ffunction-sections \
             -fdata-sections \
             -fno-rtti \
             -fno-exceptions \
             -fno-unwind-tables \
             -fno-asynchronous-unwind-tables \
             -Wall \
             -Wextra \
             -Werror
    INCLUDES = -I. -I./distingNT_API/include
    LDFLAGS = -Wl,--relocatable -nostdlib
    OUTPUT = $(OUTPUT_DIR)/$(PLUGIN_NAME).o
    OBJECTS = $(patsubst %.cpp, $(BUILD_DIR)/%.o, $(SOURCES))
    CHECK_CMD = $(ARM_NM) $(OUTPUT) | grep ' U ' || true
    SIZE_CMD = $(ARM_SIZE) -A $(OUTPUT)

else ifeq ($(TARGET),test)
    ifeq ($(UNAME_S),Darwin)
        CXX = clang++
        CFLAGS = -std=c++11 -fPIC -Os -Wall -Wextra -Werror -fno-rtti -fno-exceptions
        LDFLAGS = -dynamiclib -undefined dynamic_lookup
        EXT = dylib
    endif

    ifeq ($(UNAME_S),Linux)
        CXX = g++
        CFLAGS = -std=c++11 -fPIC -Os -Wall -Wextra -Werror -fno-rtti -fno-exceptions
        LDFLAGS = -shared
        EXT = so
    endif

    ifeq ($(OS),Windows_NT)
        CXX = g++
        CFLAGS = -std=c++11 -fPIC -Os -Wall -Wextra -Werror -fno-rtti -fno-exceptions
        LDFLAGS = -shared
        EXT = dll
    endif

    INCLUDES = -I. -I./distingNT_API/include
    OUTPUT = $(OUTPUT_DIR)/$(PLUGIN_NAME).$(EXT)
    CHECK_CMD = nm $(OUTPUT) | grep ' U ' || true
    SIZE_CMD = ls -lh $(OUTPUT)
endif

all: $(OUTPUT)

ifeq ($(TARGET),hardware)
$(OUTPUT): $(OBJECTS)
	@mkdir -p $(OUTPUT_DIR)
	$(CXX) $(CFLAGS) $(LDFLAGS) -o $@ $^
	@echo "Built: $@"
	@$(SIZE_CMD)

$(BUILD_DIR)/%.o: %.cpp granimator_counters.h | $(BUILD_DIR)
	$(CXX) $(CFLAGS) $(INCLUDES) -c -o $@ $<

else ifeq ($(TARGET),test)
$(OUTPUT): $(SOURCES) granimator_counters.h
	@mkdir -p $(OUTPUT_DIR)
	$(CXX) $(CFLAGS) $(INCLUDES) $(LDFLAGS) -o $@ $(SOURCES)
	@echo "Built: $@"
endif

$(HARNESS_BIN): $(HARNESS_SOURCES) $(HARNESS_C_SOURCES) granimator_counters.h | $(BUILD_DIR)
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Werror -I. -I./distingNT_API/include -c $(HARNESS_C_SOURCES) -o $(BUILD_DIR)/nt_host_globals.o
	$(HOST_CXX) -std=c++11 -O2 -Wall -Wextra -Werror -fno-rtti -fno-exceptions -DGRANIMATOR_TEST_COUNTERS=1 -I. -I./distingNT_API/include -c $(SOURCES) -o $(BUILD_DIR)/granimator_harness_plugin.o
	$(HOST_CXX) -std=c++11 -O2 -Wall -Wextra -Werror -fno-rtti -fno-exceptions -DGRANIMATOR_TEST_COUNTERS=1 -I. -I./distingNT_API/include -c tests/harness.cpp -o $(BUILD_DIR)/harness_main.o
	$(HOST_CXX) -O2 $(BUILD_DIR)/nt_host_globals.o $(BUILD_DIR)/granimator_harness_plugin.o $(BUILD_DIR)/harness_main.o -lm -lpthread -ldl -o $@
	@echo "Built: $@"

$(KIT_BIN): $(KIT_SOURCES) $(HARNESS_C_SOURCES) granimator_counters.h | $(BUILD_DIR)
	$(HOST_CC) -std=c11 -O2 -Wall -Wextra -Werror -I. -I./distingNT_API/include -c $(HARNESS_C_SOURCES) -o $(BUILD_DIR)/nt_host_globals.o
	$(HOST_CXX) -std=c++11 -O2 -Wall -Wextra -Werror -fno-rtti -fno-exceptions -DGRANIMATOR_TEST_COUNTERS=1 -I. -I./distingNT_API/include -c $(SOURCES) -o $(BUILD_DIR)/granimator_harness_plugin.o
	$(HOST_CXX) -std=c++11 -O2 -Wall -Wextra -Werror -fno-rtti -fno-exceptions -DGRANIMATOR_TEST_COUNTERS=1 -I. -I./distingNT_API/include -c tests/listening_kit.cpp -o $(BUILD_DIR)/listening_kit_main.o
	$(HOST_CXX) -O2 $(BUILD_DIR)/nt_host_globals.o $(BUILD_DIR)/granimator_harness_plugin.o $(BUILD_DIR)/listening_kit_main.o -lm -o $@
	@echo "Built: $@"

$(BUILD_DIR):
	@mkdir -p $(BUILD_DIR)

hardware:
	@$(MAKE) TARGET=hardware

test:
	@$(MAKE) TARGET=test

harness: $(HARNESS_BIN)
	@./$(HARNESS_BIN)

kit: $(KIT_BIN)
	@./$(KIT_BIN) --out $(KIT_OUT_DIR) --seed $(KIT_SEED)

both: hardware test

verify:
	@$(MAKE) TARGET=hardware
	@$(MAKE) TARGET=test
	@$(MAKE) check TARGET=hardware
	@$(MAKE) inspect TARGET=hardware
	@$(MAKE) harness

check: $(OUTPUT)
	@$(CHECK_CMD)

size: $(OUTPUT)
	@$(SIZE_CMD)

ifeq ($(TARGET),hardware)
inspect: $(OUTPUT)
	@$(ARM_READELF) -h $(OUTPUT) | grep -Eq 'Class:[[:space:]]+ELF32' \
		|| (echo "Plugin is not ELF32" >&2; exit 1)
	@$(ARM_READELF) -h $(OUTPUT) | grep -Eq 'Data:[[:space:]]+2.s complement, little endian' \
		|| (echo "Plugin is not little-endian" >&2; exit 1)
	@$(ARM_READELF) -h $(OUTPUT) | grep -Eq 'Type:[[:space:]]+REL' \
		|| (echo "Plugin is not a relocatable object" >&2; exit 1)
	@$(ARM_READELF) -h $(OUTPUT) | grep -Eq 'Machine:[[:space:]]+ARM' \
		|| (echo "Plugin is not built for ARM" >&2; exit 1)
	@$(ARM_NM) --defined-only $(OUTPUT) | grep -Eq '[[:space:]]pluginEntry$$' \
		|| (echo "pluginEntry export is missing" >&2; exit 1)
	@echo "PASS: $(OUTPUT) is a little-endian relocatable ARM plugin with pluginEntry"
	@if $(ARM_NM) -u $(OUTPUT) | grep -Eq '(malloc|calloc|realloc|free|_Zn[wa]|_Zd[al]|pthread|mutex|lock|printf|fprintf|sprintf|snprintf|puts|fwrite|fopen|open|read|write|socket|connect|abort|exit)'; then \
		echo "FAIL: Forbidden allocation/lock/I/O/network undefined symbol in $(OUTPUT)" >&2; \
		$(ARM_NM) -u $(OUTPUT) >&2; \
		exit 1; \
	fi
	@echo "PASS: Zero allocation, lock, I/O, or network undefined symbols in $(OUTPUT)"
	@echo "Review undefined symbols against the pinned API/runtime:"
	@$(ARM_NM) -u $(OUTPUT) || true
else
inspect:
	@echo "inspect is available only for TARGET=hardware" >&2
	@exit 1
endif

clean:
	rm -rf $(BUILD_DIR) $(OUTPUT_DIR)

.PHONY: all hardware test harness kit both verify check size inspect clean
