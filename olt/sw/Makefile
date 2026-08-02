ifeq ($(origin CC),default)
CC := aarch64-linux-gnu-gcc
endif
CFLAGS ?= -O2 -Wall -Wextra -Wpedantic
PREFIX ?= /usr

all: xgspon-olt

xgspon-olt: xgspon_olt.c
	$(CC) $(CFLAGS) -o $@ $<

install: xgspon-olt
	install -D -m 0755 xgspon-olt $(DESTDIR)$(PREFIX)/bin/xgspon-olt

clean:
	rm -f xgspon-olt

.PHONY: all install clean
