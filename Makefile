CC      := gcc
CFLAGS  := -O2 -Wall -Wextra -std=gnu2x $(shell pkg-config --cflags gtk4)
LDFLAGS := $(shell pkg-config --libs gtk4)

TARGET  := ant
SRCS    := ant.c protocol.c
OBJS    := $(SRCS:.c=.o)

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(OBJS) -o $@ $(LDFLAGS)

%.o: %.c protocol.h
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(TARGET) $(OBJS) *~
