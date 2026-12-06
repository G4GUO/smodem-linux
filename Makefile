# Makefile for smodem on Linux -- plain GNU make, no CMake needed.
#
#   make                 build bin/smodem with the Radioberry radio
#   make RADIO=0         build without the radio (DSP only)
#   make DEBUG=1         -O0 -g, no optimisation
#   make NATIVE=1        -march=native
#   make V=1             show the full compiler command lines
#   make run             build and run
#   make clean           remove obj/ and bin/
#
# The radio is the vendored Radioberry C library in radioberry/; set RB_DIR to point
# somewhere else.  radioberry.c is compiled as C and linked in.

# --- configuration ---------------------------------------------------------
CC          := g++
BBC         := gcc
BIN         := bin/smodem
OBJDIR      := obj
SRCDIR      := smodem
RB_DIR      ?= radioberry
EXTRA_INC   :=
SRCS        := $(wildcard $(SRCDIR)/*.cpp) $(wildcard $(SRCDIR)/*/*.cpp)
CSRC        :=

RADIO       ?= 1
DEBUG       ?= 0
NATIVE      ?= 0
V           ?= 0

ifeq ($(V),1)
  Q :=
else
  Q := @
endif

# --- flags -----------------------------------------------------------------
# _GNU_SOURCE: the sources use M_PI and friends, which glibc hides otherwise.
CXXFLAGS    := -std=c++17 -D_GNU_SOURCE -MMD -MP
CXXFLAGS    += -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare
CXXFLAGS    += -Wno-unused-but-set-variable
CXXFLAGS    += -I$(SRCDIR) -I$(EXTRA_INC)
LDLIBS      := -lm -pthread

ifeq ($(DEBUG),1)
  CXXFLAGS  += -O0 -g
else
  CXXFLAGS  += -O2
endif

ifeq ($(NATIVE),1)
  CXXFLAGS  += -march=native
endif

# --- radio ----------------------------------------------------------------
# mdefs.h defines __RADIO__ unless SMODEM_NO_RADIO is set; radio.cpp and radioberry.c
# are then both built, and without them the modem runs its DSP path only.
ifeq ($(RADIO),1)
  ifeq ($(wildcard $(RB_DIR)/radioberry.c),)
    $(error RADIO=1 but $(RB_DIR)/radioberry.c was not found: set RB_DIR)
  endif
  CSRC      := $(RB_DIR)/radioberry.c
  CXXFLAGS  += -I$(RB_DIR)
  LDLIBS    += -lpthread
  $(info Radio: Radioberry, $(RB_DIR))
else
  SRCS      := $(filter-out $(SRCDIR)/radio.cpp,$(SRCS))
  CXXFLAGS  += -DSMODEM_NO_RADIO
  LDLIBS    += -lpthread
  $(info Radio: off -- DSP only)
endif

# --- objects ---------------------------------------------------------------
OBJS        := $(SRCS:$(SRCDIR)/%.cpp=$(OBJDIR)/%.o) \
               $(patsubst %.c,$(OBJDIR)/%.o,$(notdir $(CSRC)))
DEPS        := $(OBJS:.o=.d)

# --- rules -----------------------------------------------------------------
.PHONY: all clean run help rstest rrctest fectest symtest walshtest sampletest bertest ratetest controltest eqtest blockloop consumetest blockservicetest streamtest largetest modematest profilechangetest sensetest tablecheck blocktable airtest demo demo-radio

all: $(BIN)

$(BIN): $(OBJS) | $(dir $(BIN))
	@echo "  LD      $@"
	$(Q)$(CC) $(CXXFLAGS) -o $@ $(OBJS) $(LDLIBS)
	@echo "built $@"

# A stamp of the flags.  Changing RADIO, DEBUG or NATIVE changes what the objects
# should contain, and make cannot see that in the sources, so the stamp is a
# prerequisite of every object: when it changes, everything rebuilds.  The machine's
# architecture is in the stamp too: this tree lives on a network share, so a build run
# on a Raspberry Pi leaves ARM objects and an ARM binary beside this host's x86 ones,
# and the next local link would either fail or -- worse -- a stale ARM binary would be
# left in bin/ and refuse to run with "Exec format error".
.PHONY: FORCE
FORCE:

$(OBJDIR)/.config: FORCE | $(OBJDIR)
	@echo '$(shell uname -m) $(CXXFLAGS) $(LDLIBS)' > $@.tmp
	@cmp -s $@.tmp $@ && rm -f $@.tmp || { mv -f $@.tmp $@; echo "  CONFIG  flags changed, rebuilding"; }

$(OBJS): $(OBJDIR)/.config

$(OBJDIR)/%.o: $(SRCDIR)/%.cpp | $(OBJDIR)
	@mkdir -p $(dir $@)
	@echo "  CXX     $<"
	$(Q)$(CC) $(CXXFLAGS) -c $< -o $@

# The radio library is C: compile it with the C compiler and C flags.
$(OBJDIR)/%.o: $(RB_DIR)/%.c | $(OBJDIR)
	@echo "  CC      $<"
	$(Q)$(BBC) -O2 -std=c99 -D_POSIX_C_SOURCE=200809L -I$(RB_DIR) -MMD -MP -c $< -o $@

$(OBJDIR) $(dir $(BIN)):
	@mkdir -p $@

run: $(BIN)
	./$(BIN)

# Resampler check: a tone through every rate the modem can ask for must come out at the
# same frequency and the samples must come out at exactly in/out the rate.
rstest: $(OBJDIR)/resample.o | $(OBJDIR)
	@echo "  CXX     tests/rstest.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/rstest.cpp $(OBJDIR)/resample.o -o $(OBJDIR)/rstest $(LDLIBS)
	@./$(OBJDIR)/rstest

# RRC check: the five-phase filter must be the two-phase filter sampled more often.
rrctest: $(OBJDIR)/resample.o $(OBJDIR)/rrc.o $(OBJDIR)/dsp.o | $(OBJDIR)
	@echo "  CXX     tests/rrctest.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/rrctest.cpp $(OBJDIR)/resample.o $(OBJDIR)/rrc.o $(OBJDIR)/dsp.o -o $(OBJDIR)/rrctest $(LDLIBS)
	@./$(OBJDIR)/rrctest

# Coding-chain round trip over every valid Appendix D mode (no radio, no DSP).
OBJS_NOMAIN := $(filter-out $(OBJDIR)/smodem.o,$(OBJS))
$(OBJDIR)/fectest: tests/fec_roundtrip.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/fec_roundtrip.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/fec_roundtrip.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

fectest: $(OBJDIR)/fectest
	@./$(OBJDIR)/fectest

$(OBJDIR)/symtest: tests/symbol_loopback.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/symbol_loopback.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/symbol_loopback.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

symtest: $(OBJDIR)/symtest
	@./$(OBJDIR)/symtest

$(OBJDIR)/walshtest: tests/walsh_loopback.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/walsh_loopback.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/walsh_loopback.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

walshtest: $(OBJDIR)/walshtest
	@./$(OBJDIR)/walshtest

$(OBJDIR)/sampletest: tests/sample_loopback.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/sample_loopback.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/sample_loopback.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

sampletest: $(OBJDIR)/sampletest
	@./$(OBJDIR)/sampletest

$(OBJDIR)/rate_plan_test: tests/rate_plan_test.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/rate_plan_test.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/rate_plan_test.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

ratetest: $(OBJDIR)/rate_plan_test
	@./$(OBJDIR)/rate_plan_test

$(OBJDIR)/controltest: tests/control_test.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/control_test.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/control_test.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

controltest: $(OBJDIR)/controltest
	@./$(OBJDIR)/controltest

# Multi-block loopback: one preamble for several blocks, and one preamble per block.
$(OBJDIR)/blockloop: tests/block_loopback.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/block_loopback.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/block_loopback.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

blockloop: $(OBJDIR)/blockloop
	@./$(OBJDIR)/blockloop

# Consumed-samples API: two bursts decoded by successive appd_rx_process_ex() calls.
$(OBJDIR)/consumetest: tests/consume_test.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/consume_test.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/consume_test.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

consumetest: $(OBJDIR)/consumetest
	@./$(OBJDIR)/consumetest

# Block service: 100 transmit/receive cycles through BlockModem, byte exact.
$(OBJDIR)/blockservicetest: tests/block_service_test.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/block_service_test.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/block_service_test.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

blockservicetest: $(OBJDIR)/blockservicetest
	@./$(OBJDIR)/blockservicetest

# Continuous receive worker: numbered blocks through a loopback, checked in order.
$(OBJDIR)/streamtest: tests/stream_worker_test.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/stream_worker_test.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/stream_worker_test.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

streamtest: $(OBJDIR)/streamtest
	@./$(OBJDIR)/streamtest

# A payload larger than one block, split and reassembled by the caller.
$(OBJDIR)/largetest: tests/large_transfer_test.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/large_transfer_test.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/large_transfer_test.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

largetest: $(OBJDIR)/largetest
	@./$(OBJDIR)/largetest

# The ARQ-facing interface: transmit_data(buffer, bits) plus a receive thread with DCD.
$(OBJDIR)/modematest: tests/modem_api_test.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/modem_api_test.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/modem_api_test.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

modematest: $(OBJDIR)/modematest
	@./$(OBJDIR)/modematest

# Reconfiguring between bursts, and a receiver configured for a mode other than the one
# that arrives.  Needs SMODEM_NO_READER=1 for long bursts (the loopback queues them at once).
$(OBJDIR)/profilechangetest: tests/profile_change_test.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/profile_change_test.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/profile_change_test.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

profilechangetest: $(OBJDIR)/profilechangetest
	@SMODEM_NO_READER=1 ./$(OBJDIR)/profilechangetest

# The phase-coherence detector on its own: synthetic 8PSK, noise and the F.1487 Poor channel.
$(OBJDIR)/sensetest: tests/sense_test.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/sense_test.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/sense_test.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

# The integration example in examples/ (also embedded in INTEGRATION.md).
$(OBJDIR)/loopback_demo: examples/loopback_demo.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     examples/loopback_demo.cpp"
	$(Q)$(CC) $(CXXFLAGS) examples/loopback_demo.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

demo: $(OBJDIR)/loopback_demo
	@./$(OBJDIR)/loopback_demo

# The radio integration example: needs RADIO=1 and the boards (see examples/radio_demo.cpp).
$(OBJDIR)/radio_demo: examples/radio_demo.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     examples/radio_demo.cpp"
	$(Q)$(CC) $(CXXFLAGS) examples/radio_demo.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

demo-radio: $(OBJDIR)/radio_demo
	@./$(OBJDIR)/radio_demo

sensetest: $(OBJDIR)/sensetest
	@./$(OBJDIR)/sensetest

# Internal consistency of the transcribed standard tables.
$(OBJDIR)/tablecheck: tests/table_check.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/table_check.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/table_check.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

tablecheck: $(OBJDIR)/tablecheck
	@./$(OBJDIR)/tablecheck

$(OBJDIR)/blocktable: tests/block_table.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/block_table.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/block_table.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

blocktable: $(OBJDIR)/blocktable
	@./$(OBJDIR)/blocktable

# Live test between two radios through the Modem interface (needs RADIO=1 and the boards).
$(OBJDIR)/airtest: tests/air_test.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/air_test.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/air_test.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

airtest: $(OBJDIR)/airtest
	@./$(OBJDIR)/airtest $(ARGS)

# Equaliser solver checks: constant and time-varying block least squares.
$(OBJDIR)/eqtest: tests/eq_block_test.cpp $(OBJS_NOMAIN) | $(OBJDIR)
	@echo "  CXX     tests/eq_block_test.cpp"
	$(Q)$(CC) $(CXXFLAGS) tests/eq_block_test.cpp $(OBJS_NOMAIN) -o $@ $(LDLIBS)

eqtest: $(OBJDIR)/eqtest
	@./$(OBJDIR)/eqtest

# AWGN waterfall: 3 kHz waveform 5 (rate 3/4), medium interleave, K=7.
# Override the mode/SNR range on the command line, e.g.
#   make bertest SAMPLE_EBN0=...
bertest: $(OBJDIR)/sampletest
	@for e in 4 6 8 10; do \
		SAMPLE_EBN0=$$e SAMPLE_TRIALS=20 SAMPLE_ILEN=1 SAMPLE_CK=0 \
		./$(OBJDIR)/sampletest 0 5; \
	done

clean:
	rm -rf $(OBJDIR) bin

help:
	@sed -n '2,12p' Makefile | sed 's/^# \{0,1\}//'

-include $(DEPS)
