PROGNAME=dump1090

DUMP1090_VERSION ?= 11.2x

CFLAGS ?= -O3 -g
DUMP1090_CFLAGS := -std=c11 -fno-common -Wall -Wmissing-declarations -Werror -Wformat-signedness -W
DUMP1090_CPPFLAGS := -I. -D_POSIX_C_SOURCE=200112L -DMODES_DUMP1090_VERSION=\"$(DUMP1090_VERSION)\" -DMODES_DUMP1090_VARIANT=\"dump1090-fa\"
DUMP1090_CPPFLAGS += -DDEMOD_2400X -DUSE_MAGNITUDE -DDEMOD_2400X_COHERENT
 
LIBS = -lpthread -lm
SDR_OBJ = cpu.o sdr.o fifo.o sdr_ifile.o dsp/helpers/tables.o

# Airspy support has to be asked for with AIRSPY=yes: there is no library to detect, as it is only
# needed when running
AIRSPY ?= no

# The RTL-SDR driver: our own copy (see librtlsdr/README.md), or no for the installed librtlsdr
ifdef RTLSDR_PREFIX
  RTLSDR_BUNDLED ?= no
else
  RTLSDR_BUNDLED ?= yes
endif

# Try to autodetect available libraries via pkg-config if no explicit setting was used
PKGCONFIG=$(shell pkg-config --version >/dev/null 2>&1 && echo "yes" || echo "no")
ifeq ($(PKGCONFIG), yes)
  ifndef RTLSDR
    ifdef RTLSDR_PREFIX
      RTLSDR := yes
    else ifeq ($(RTLSDR_BUNDLED), yes)
      RTLSDR := $(shell pkg-config --exists libusb-1.0 && echo "yes" || echo "no")
    else
      RTLSDR := $(shell pkg-config --exists librtlsdr && echo "yes" || echo "no")
    endif
  endif

  ifndef BLADERF
    BLADERF := $(shell pkg-config --exists libbladeRF && echo "yes" || echo "no")
  endif

  ifndef HACKRF
    HACKRF := $(shell pkg-config --exists libhackrf && echo "yes" || echo "no")
  endif

  ifndef LIMESDR
    LIMESDR := $(shell pkg-config --exists LimeSuite && echo "yes" || echo "no")
  endif

  ifndef SOAPYSDR
    SOAPYSDR := $(shell pkg-config --exists SoapySDR && echo "yes" || echo "no")
  endif
else
  # pkg-config not available. Only use explicitly enabled libraries.
  RTLSDR ?= no
  BLADERF ?= no
  HACKRF ?= no
  LIMESDR ?= no
  SOAPYSDR ?= no
endif

BUILD_UNAME := $(shell uname)
BUILD_ARCH := $(shell uname -m)

UNAME ?= $(BUILD_UNAME)
ARCH ?= $(BUILD_ARCH)

ifeq ($(UNAME), Linux)
  DUMP1090_CPPFLAGS += -D_DEFAULT_SOURCE
  LIBS += -lrt
  LIBS_USB += -lusb-1.0
  LIBS_CURSES := -lncurses
endif

ifeq ($(UNAME), Darwin)
  ifneq ($(shell sw_vers -productVersion | egrep '^10\.([0-9]|1[01])\.'),) # Mac OS X ver <= 10.11
    DUMP1090_CPPFLAGS += -DMISSING_GETTIME
    COMPAT += compat/clock_gettime/clock_gettime.o
  endif
  DUMP1090_CPPFLAGS += -DMISSING_NANOSLEEP
  COMPAT += compat/clock_nanosleep/clock_nanosleep.o
  ifeq ($(PKGCONFIG), yes)
    LIBS_SDR += $(shell pkg-config --libs-only-L libusb-1.0)
  endif
  LIBS_USB += -lusb-1.0
  LIBS_CURSES := -lncurses
endif

ifeq ($(UNAME), OpenBSD)
  DUMP1090_CPPFLAGS += -DMISSING_NANOSLEEP
  COMPAT += compat/clock_nanosleep/clock_nanosleep.o
  LIBS_USB += -lusb-1.0
  LIBS_CURSES := -lncurses
endif

ifeq ($(UNAME), FreeBSD)
  DUMP1090_CPPFLAGS += -D_DEFAULT_SOURCE
  LIBS += -lrt
  LIBS_USB += -lusb
  LIBS_CURSES := -lncurses
endif

ifeq ($(UNAME), NetBSD)
  DUMP1090_CPPFLAGS += -D_DEFAULT_SOURCE
  LIBS += -lrt
  LIBS_USB += -lusb-1.0
  LIBS_CURSES := -lcurses
endif

RTLSDR ?= yes
BLADERF ?= yes

RTLSDR_OBJ := $(patsubst %.c,%.o,$(wildcard librtlsdr/*.c))

ifeq ($(RTLSDR), yes)
  SDR_OBJ += sdr_rtlsdr.o
  DUMP1090_CPPFLAGS += -DENABLE_RTLSDR

  ifeq ($(RTLSDR_BUNDLED), yes)
    SDR_OBJ += $(RTLSDR_OBJ)
    DUMP1090_CPPFLAGS += -Ilibrtlsdr -DRTLSDR_BUNDLED
    LIBS_SDR += $(shell pkg-config --libs-only-L libusb-1.0 2>/dev/null) $(LIBS_USB)
  else ifdef RTLSDR_PREFIX
    DUMP1090_CPPFLAGS += -I$(RTLSDR_PREFIX)/include
    ifeq ($(STATIC), yes)
      LIBS_SDR += -L$(RTLSDR_PREFIX)/lib -Wl,-Bstatic -lrtlsdr -Wl,-Bdynamic $(LIBS_USB)
    else
      LIBS_SDR += -L$(RTLSDR_PREFIX)/lib -lrtlsdr $(LIBS_USB)
    endif
  else
    # some packaged .pc files are massively broken, try to handle it

    # FreeBSD's librtlsdr.pc includes -std=gnu89 in cflags
    # some linux librtlsdr packages return a bare -I/ with no path in --cflags
    RTLSDR_CFLAGS := $(shell pkg-config --cflags librtlsdr)
    RTLSDR_CFLAGS := $(filter-out -std=%,$(RTLSDR_CFLAGS))
    RTLSDR_CFLAGS := $(filter-out -I/,$(RTLSDR_CFLAGS))
    DUMP1090_CFLAGS += $(RTLSDR_CFLAGS)

    # some linux librtlsdr packages return a bare -L with no path in --libs
    # which horribly confuses things because it eats the next option on the command line
    RTLSDR_LFLAGS := $(shell pkg-config --libs-only-L librtlsdr)
    ifeq ($(RTLSDR_LFLAGS),-L)
      LIBS_SDR += $(shell pkg-config --libs-only-l --libs-only-other librtlsdr)
    else
      LIBS_SDR += $(shell pkg-config --libs librtlsdr)
    endif
  endif
endif

ifeq ($(AIRSPY), yes)
  SDR_OBJ += sdr_airspy.o
  DUMP1090_CPPFLAGS += -DENABLE_AIRSPY
  LIBS_SDR += -ldl
endif

ifeq ($(BLADERF), yes)
  SDR_OBJ += sdr_bladerf.o
  DUMP1090_CPPFLAGS += -DENABLE_BLADERF
  DUMP1090_CFLAGS += $(shell pkg-config --cflags libbladeRF)
  LIBS_SDR += $(shell pkg-config --libs libbladeRF)
endif

ifeq ($(HACKRF), yes)
  SDR_OBJ += sdr_hackrf.o
  DUMP1090_CPPFLAGS += -DENABLE_HACKRF
  DUMP1090_CFLAGS += $(shell pkg-config --cflags libhackrf)
  LIBS_SDR += $(shell pkg-config --libs libhackrf)
endif

ifeq ($(LIMESDR), yes)
  SDR_OBJ += sdr_limesdr.o
  DUMP1090_CPPFLAGS += -DENABLE_LIMESDR
  DUMP1090_CFLAGS += $(shell pkg-config --cflags LimeSuite)
  LIBS_SDR += $(shell pkg-config --libs LimeSuite)
endif

ifeq ($(SOAPYSDR), yes)
  SDR_OBJ += sdr_soapy.o
  DUMP1090_CPPFLAGS += -DENABLE_SOAPYSDR
  DUMP1090_CFLAGS += $(shell pkg-config --cflags SoapySDR)
  LIBS_SDR += $(shell pkg-config --libs SoapySDR)
endif


##
## starch (runtime DSP code selection) mix, architecture-specific
##

ifeq ($(ARCH),x86_64)
  # AVX, AVX2
  STARCH_MIX := x86
  DUMP1090_CPPFLAGS += -DSTARCH_MIX_X86
else ifeq ($(ARCH),amd64)
  # this is the Debian naming of x86_64
  STARCH_MIX := x86
  DUMP1090_CPPFLAGS += -DSTARCH_MIX_X86
else ifeq ($(findstring aarch,$(ARCH)),aarch)
  STARCH_MIX := aarch64
  DUMP1090_CPPFLAGS += -DSTARCH_MIX_AARCH64
else ifeq ($(findstring arm64,$(ARCH)),arm64)
  # Apple calls this arm64, not aarch64
  STARCH_MIX := aarch64
  DUMP1090_CPPFLAGS += -DSTARCH_MIX_AARCH64
else ifeq ($(findstring arm,$(ARCH)),arm)
  # ARMv7 NEON
  STARCH_MIX := arm
  DUMP1090_CPPFLAGS += -DSTARCH_MIX_ARM
else
  STARCH_MIX := generic
  DUMP1090_CPPFLAGS += -DSTARCH_MIX_GENERIC
endif

all: showconfig dump1090 view1090 starch-benchmark

ALL_CCFLAGS := $(CPPFLAGS) $(DUMP1090_CPPFLAGS) $(CFLAGS) $(DUMP1090_CFLAGS)

STARCH_COMPILE := $(CC) $(ALL_CCFLAGS) -c
include dsp/generated/makefile.$(STARCH_MIX)

showconfig:
	@echo "Building with:" >&2
	@echo "  Version string:   $(DUMP1090_VERSION)" >&2
	@echo "  Architecture:     $(ARCH)" >&2
	@echo "  DSP mix:          $(STARCH_MIX)" >&2
	@echo "  RTLSDR support:   $(RTLSDR)" >&2
	@echo "  RTLSDR driver:    $(if $(filter yes,$(RTLSDR_BUNDLED)),own copy,installed librtlsdr)" >&2
	@echo "  Airspy support:   $(AIRSPY)" >&2
	@echo "  BladeRF support:  $(BLADERF)" >&2
	@echo "  HackRF support:   $(HACKRF)" >&2
	@echo "  LimeSDR support:  $(LIMESDR)" >&2
	@echo "  SoapySDR support: $(SOAPYSDR)" >&2

%.o: %.c *.h
	$(CC) $(ALL_CCFLAGS) -c $< -o $@

# Not our code: without our warnings
$(RTLSDR_OBJ): librtlsdr/%.o: librtlsdr/%.c librtlsdr/*.h
	$(CC) $(CPPFLAGS) -DDETACH_KERNEL_DRIVER -Ilibrtlsdr $(shell pkg-config --cflags libusb-1.0 2>/dev/null) $(CFLAGS) -w -c $< -o $@

dump1090: dump1090.o anet.o interactive.o mode_ac.o mode_s.o comm_b.o net_io.o crc.o demod_2400.o demod_2400x.o demod_2400x_coherent.o stats.o cpr.o icao_filter.o track.o dedup.o util.o convert.o airspy.o ais_charset.o adaptive.o gainsplit.o $(SDR_OBJ) $(COMPAT) $(STARCH_OBJS)
	$(CC) -g -o $@ $^ $(LDFLAGS) $(LIBS) $(LIBS_SDR) $(LIBS_CURSES)

view1090: view1090.o anet.o interactive.o mode_ac.o mode_s.o comm_b.o net_io.o crc.o stats.o cpr.o icao_filter.o track.o dedup.o util.o ais_charset.o sdr_stub.o $(COMPAT)
	$(CC) -g -o $@ $^ $(LDFLAGS) $(LIBS) $(LIBS_CURSES)

faup1090: faup1090.o anet.o mode_ac.o mode_s.o comm_b.o net_io.o crc.o stats.o cpr.o icao_filter.o track.o dedup.o util.o ais_charset.o sdr_stub.o $(COMPAT)
	$(CC) -g -o $@ $^ $(LDFLAGS) $(LIBS)

starch-benchmark: cpu.o dsp/helpers/tables.o $(STARCH_OBJS) $(STARCH_BENCHMARK_OBJ)
	$(CC) -g -o $@ $^ $(LDFLAGS) $(LIBS)

clean:
	rm -f *.o librtlsdr/*.o oneoff/*.o compat/clock_gettime/*.o compat/clock_nanosleep/*.o dsp/generated/*.o dsp/helpers/*.o dump1090 view1090 faup1090 cprtests crctests oneoff/convert_benchmark oneoff/decode_comm_b oneoff/dsp_error_measurement oneoff/uc8_capture_stats starch-benchmark

test: cprtests starch-benchmark
	./cprtests
	./starch-benchmark -V

cprtests: cpr.o cprtests.o
	$(CC) $(ALL_CCFLAGS) -g -o $@ $^ -lm

crctests: crc.c crc.h
	$(CC) $(ALL_CCFLAGS) -g -DCRCDEBUG -o $@ $<

benchmarks: oneoff/convert_benchmark
	oneoff/convert_benchmark

oneoff/convert_benchmark: oneoff/convert_benchmark.o convert.o util.o dsp/helpers/tables.o cpu.o $(STARCH_OBJS)
	$(CC) $(ALL_CCFLAGS) -g -o $@ $^ -lm -lpthread

oneoff/decode_comm_b: oneoff/decode_comm_b.o comm_b.o ais_charset.o
	$(CC) $(ALL_CCFLAGS) -g -o $@ $^ -lm

oneoff/dsp_error_measurement: oneoff/dsp_error_measurement.o dsp/helpers/tables.o cpu.o $(STARCH_OBJS)
	$(CC) $(ALL_CCFLAGS) -g -o $@ $^ -lm

oneoff/uc8_capture_stats: oneoff/uc8_capture_stats.o
	$(CC) $(ALL_CCFLAGS) -g -o $@ $^ -lm

starchgen:
	dsp/starchgen.py .

.PHONY: wisdom.local
wisdom.local: starch-benchmark
	./starch-benchmark -i 5 -o wisdom.local mean_power_u16 mean_power_u16_aligned magnitude_uc8 magnitude_uc8_aligned
	./starch-benchmark -i 5 -r wisdom.local -o wisdom.local
