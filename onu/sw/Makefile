ifeq ($(origin CC),default)
CC := aarch64-linux-gnu-gcc
endif
CFLAGS ?= -O2 -Wall -Wextra -Wpedantic
PREFIX ?= /usr

all: xgspon-onu

xgspon-onu: xgspon_onu.c
	$(CC) $(CFLAGS) -o $@ $<

install: xgspon-onu
	install -D -m 0755 xgspon-onu $(DESTDIR)$(PREFIX)/bin/xgspon-onu

clean:
	rm -f xgspon-onu

.PHONY: all install clean
