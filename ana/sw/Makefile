ifeq ($(origin CC),default)
CC := aarch64-linux-gnu-gcc
endif
CFLAGS ?= -O2 -Wall -Wextra -Wpedantic
PREFIX ?= /usr

all: xgspon-ana

xgspon-ana: xgspon_ana.c
	$(CC) $(CFLAGS) -o $@ $<

install: xgspon-ana
	install -D -m 0755 xgspon-ana $(DESTDIR)$(PREFIX)/bin/xgspon-ana

clean:
	rm -f xgspon-ana

.PHONY: all install clean
