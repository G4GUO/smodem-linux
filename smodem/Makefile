# The build lives one level up: the Makefile, the vendored radioberry library and
# this directory's sources come together there.  Every target is forwarded, so
#   cd smodem && make          # and make clean, make run, make RADIO=0 ...
# behave exactly as they do from the project root.
.DEFAULT_GOAL := all
.PHONY: all
.PHONY: %

all:
	@$(MAKE) --no-print-directory -C .. all

%:
	@$(MAKE) --no-print-directory -C .. $@
