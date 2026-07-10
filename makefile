# Makefile for SRC1212 refactored project
# Builds source files from src/ and places object files in build/ and final executable in bin/.
# Note: 在 Windows 环境下，当前系统的 make 可能是 mingw-get，而非 GNU Make。
#       需要安装真正的 GNU Make 或使用支持的构建环境。
CC = gcc
CFLAGS = -Wall -Wextra -pthread -Iinclude
LDFLAGS = -lm -lwiringPi
SRCDIR = src
INCDIR = include
OBJDIR = build
BINDIR = bin
TARGET = mytool

SRCS = $(wildcard $(SRCDIR)/*.c)
OBJS = $(patsubst $(SRCDIR)/%.c,$(OBJDIR)/%.o,$(SRCS))
TOOLSDIR = tools
TOOLSRCS = $(wildcard $(TOOLSDIR)/*.c)
TOOLS = $(patsubst $(TOOLSDIR)/%.c,$(BINDIR)/%,$(TOOLSRCS))

.PHONY: all clean tools

all: $(BINDIR)/$(TARGET)

$(BINDIR)/$(TARGET): $(OBJS) | $(BINDIR)
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

$(OBJDIR)/%.o: $(SRCDIR)/%.c | $(OBJDIR)
	$(CC) $(CFLAGS) -c $< -o $@

tools: $(TOOLS)

$(BINDIR)/%: $(TOOLSDIR)/%.c | $(BINDIR)
	$(CC) $(CFLAGS) $< -o $@ $(LDFLAGS)

$(OBJDIR) $(BINDIR):
	mkdir -p $@

clean:
	rm -rf $(OBJDIR) $(BINDIR)/$(TARGET) $(TOOLS)
