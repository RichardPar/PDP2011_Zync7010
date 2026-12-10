# Makefile for pdp11-hostd.
#
# Works both standalone on a host (`make`) and under Yocto/PetaLinux, where
# bitbake's oe_runmake passes CC / CFLAGS / LDFLAGS for the ARM target. The
# `?=` assignments let those override these defaults; -pthread is added on
# the rules themselves so it survives an oe_runmake CFLAGS override (the web
# server, the panel push and the network rx/tx paths all need it).
#
# Two build products:
#   libhttpd.a    the embedded HTTP/1.1 + WebSocket server (httpd.c) - no
#                 external dependencies, so nothing new enters the rootfs
#   pdp11-hostd   the daemon, which links it, plus xu_deuna.o (the software
#                 DEUNA - see xu_deuna.c)
#
# www_data.h is generated from www/ by mkwww.sh, so the front panel travels
# inside the binary: scripts/deploy_pdp11_hostd.sh installs the daemon by
# copying one ARM ELF to the board, and a UI served from /usr/share would go
# stale behind it. (-W still serves from a directory when iterating.)

CC      ?= cc
AR      ?= ar
CFLAGS  ?= -O2 -Wall
LDFLAGS ?=

PROG     = pdp11-hostd
LIB      = libhttpd.a
DESTDIR ?=
bindir  ?= /usr/bin

WWW      = www/index.html www/panel.css www/panel.js www/favicon.svg

all: $(PROG)

www_data.h: mkwww.sh $(WWW)
	sh ./mkwww.sh $@ $(WWW)

httpd.o: httpd.c httpd.h
	$(CC) $(CFLAGS) -pthread -c -o $@ $<

$(LIB): httpd.o
	$(AR) rcs $@ $^

# The software DEUNA (port commands, descriptor rings, tap I/O). Its own
# translation unit rather than more of pdp11-hostd.c: it is a self-contained
# device implementation with one small interface, and keeping it separate is
# what makes it diffable against SIMH's pdp11_xu.c, which it derives from.
xu_deuna.o: xu_deuna.c xu_deuna.h pdpmem.h
	$(CC) $(CFLAGS) -pthread -c -o $@ $<

# The software MSCP disk controller (UQSSP port + MSCP command set), derived
# from SIMH's pdp11_rq.c - see mscp.c.
mscp.o: mscp.c mscp.h pdpmem.h
	$(CC) $(CFLAGS) -pthread -c -o $@ $<

$(PROG): pdp11-hostd.c www_data.h httpd.h xu_deuna.h xu_deuna.o mscp.h mscp.o $(LIB)
	$(CC) $(CFLAGS) $(LDFLAGS) -pthread -o $@ pdp11-hostd.c xu_deuna.o mscp.o $(LIB)

install: $(PROG)
	install -d $(DESTDIR)$(bindir)
	install -m 0755 $(PROG) $(DESTDIR)$(bindir)/$(PROG)

clean:
	rm -f $(PROG) $(LIB) httpd.o xu_deuna.o mscp.o www_data.h

.PHONY: all install clean
