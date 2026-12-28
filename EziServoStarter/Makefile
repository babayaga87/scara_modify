CMAKE ?= cmake
axis ?= 2
BUILD_DIR ?= build/AXIS_$(axis)

.PHONY: all configure build run serial_port_test clean validate_axis

all: build

validate_axis:
	@if ! echo "1 2 3 5 6" | grep -qw "$(axis)"; then \
		echo "Error: axis must be one of 1, 2, 3, 5, or 6"; exit 1; \
	fi

configure: validate_axis
	$(CMAKE) --fresh -S . -B $(BUILD_DIR) -DAXIS=$(axis)

build: configure
	$(CMAKE) --build $(BUILD_DIR) --target ezi_servo_test

run: build
	./$(BUILD_DIR)/ezi_servo_test

serial_port_test: configure
	$(CMAKE) --build $(BUILD_DIR) --target serial_port_test

clean:
	$(CMAKE) --build $(BUILD_DIR) --target clean
