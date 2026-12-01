CC      := gcc
CFLAGS  := -O2 -Wall -Wextra -std=gnu2x $(shell pkg-config --cflags gtk4)
LDFLAGS := $(shell pkg-config --libs gtk4)

TARGET  := ant
SRC     := ant.c

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(SRC)
	$(CC) $(CFLAGS) $< -o $@ $(LDFLAGS)

clean:
	rm -f $(TARGET) *~
