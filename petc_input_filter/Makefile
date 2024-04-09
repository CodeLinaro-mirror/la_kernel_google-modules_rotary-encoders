EXTRA_INCLUDE := -I$(KERNEL_SRC)/../google-modules/display/watch/mcu-offload/mcu_display/include
EXTRA_SYMBOLS := $(OUT_DIR)/../google-modules/display/watch/mcu-offload/mcu_display/Module.symvers

default: all

KBUILD_OPTIONS := CONFIG_INPUT_PETC_INPUT_FILTER=m \
		  ccflags-y=$(EXTRA_INCLUDE) \
		  KBUILD_EXTRA_SYMBOLS="$(EXTRA_SYMBOLS)"

all:
	$(MAKE) -C $(KERNEL_SRC) M=$(M) modules $(KBUILD_OPTIONS)

modules_install:
	$(MAKE) INSTALL_MOD_STRIP=1 M=$(M) -C $(KERNEL_SRC) modules_install

clean:
	rm -f *.o *.ko *.mod.c *.mod.o *~ .*.cmd Module.symvers
	rm -rf .tmp_versions
