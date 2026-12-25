# ====== Config ======
CXX      := g++
TARGET   := test

SRC      := source/tc_6axis.cpp source/axis_controller.cpp source/DriverConnection.cpp

# Số trục hỗ trợ: AXIS_3 hoặc AXIS_4 (cũng có thể AXIS_1/2/5/6)
AXIS     ?= AXIS_4
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Isource -Ilib -D$(AXIS)

# Thư mục chứa lib Fastech (x86/amd64 Linux, dùng cho laptop)
LIBDIR   ?= lib
LDFLAGS  ?= -L$(LIBDIR) -Wl,-rpath,'$$ORIGIN/lib'
LDLIBS   ?= -lEziMOTIONPlusR

OBJDIR   := build/$(AXIS)
OBJ      := $(SRC:%.cpp=$(OBJDIR)/%.o)

# ====== Rules ======
.PHONY: all clean run

all: $(TARGET)

$(TARGET): $(OBJ)
	$(CXX) -o $@ $^ $(LDFLAGS) $(LDLIBS)

$(OBJDIR):
	mkdir -p $(OBJDIR)

$(OBJDIR)/%.o: %.cpp | $(OBJDIR)
	mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

run: $(TARGET)
	./$(TARGET)

clean:
	$(RM) -r build
	$(RM) $(TARGET)
