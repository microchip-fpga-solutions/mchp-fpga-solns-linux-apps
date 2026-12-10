# SPDX-License-Identifier: MIT
#
# Makefile for the mchp-gpon-olt-demo application.
# Copyright (C) 2026 Microchip Technology Inc. and its subsidiaries
#
# Builds mchp-gpon-olt-demo from every .c file in this directory, linked
# against libploam, libdba and libomci. The libraries and their public
# headers can come from the source tree (../../libs) or from any directories
# that hold them (LIBDIR and INCDIR).
#
# Usage (run from this directory):
#   make                                    native build, libs from ../../libs/build
#   make LIBDIR=<dir>                       directory with the libmchp-gponoltmac-*.so
#   make INCDIR=<dir>                       directory with the public headers
#                                           (all in one flat directory)
#   make O=<dir>                            output directory (default ./build)
#   make CROSS_COMPILE=<triplet>-           cross build
#   make CC=<toolchain-gcc>                 explicit compiler
#   make clean
#
# Also run from apps/ (make APP=mchp-gpon-olt-demo), which passes the
# shared variables down.

APP     := mchp-gpon-olt-demo

CROSS_COMPILE ?=

ifeq ($(origin CC),default)
CC      := $(CROSS_COMPILE)gcc
endif

SRCDIR  := $(CURDIR)
O       ?= $(SRCDIR)/build
LIBSDIR ?= $(SRCDIR)/../../libs
LIBDIR  ?= $(LIBSDIR)/build
CFLAGS  ?= -g -O0
LDFLAGS ?=

# Headers: a flat INCDIR if given, else the libs source tree.
ifneq ($(INCDIR),)
INCS := -I$(INCDIR)
else
INCS := -I$(LIBSDIR)/common -I$(LIBSDIR)/ploam \
        -I$(LIBSDIR)/dba -I$(LIBSDIR)/omci
endif

SRCS := $(wildcard $(SRCDIR)/*.c)
HDRS := $(wildcard $(SRCDIR)/*.h)
LIBS := -lpthread -lmchp-gponoltmac-dba -lmchp-gponoltmac-ploam -lmchp-gponoltmac-omci

.PHONY: all clean

all: $(O)/$(APP)

# Rebuild when any source, header or this Makefile changes.
$(O)/$(APP): $(SRCS) $(HDRS) $(lastword $(MAKEFILE_LIST))
	@mkdir -p $(O)
	$(CC) $(CFLAGS) $(INCS) $(LDFLAGS) -o $@ $(SRCS) -L$(LIBDIR) $(LIBS)

clean:
	rm -rf $(O)
