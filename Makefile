#
# make可以加的参数包括 BOARD，USE_ALGO，RAM_BASE，RAM_SIZE
# 编译示例 make BOARD=WATCHONE RAM_BASE=0x20000000 RAM_SIZE=0x10000 USE_ALGO=SPO2_HR
# 如果编译时 make 不加参数或者上述参数中只使用几个参数，则其他参数使用的是默认参数。
# BOARD的参数有WATCHONE或者CRANELB
# RAM_BASE、RAM_SIZE对应sasos传过来的开始地址和大小
# USE_ALGO参数可以有多种组合，中间以下划线分割，包括SPO2_HR_SDNN_RRI_RR_VP
# USE_ALGO=ALL表示使能所有心率算法
# USE_ALGO=NONE表示不使能任何心率算法
#

export PATH := /xpacks/.bin:$(PATH)

USE_ALGO ?= HR_SPO2_RRI_RR
RAM_BASE ?= sasos_ram_start_addr
RAM_SIZE ?= sasos_ram_length
BOARD ?= WATCHONE
#ASRMICRO_WATCH, EPICAIGO_WATCH, ASRMICRO_EVB
CUSTOM_PRODUCT ?= ASRMICRO_WATCH
$(info ######## CUSTOM_PRODUCT=$(CUSTOM_PRODUCT) ########)

C_ARGS = "-DBOARD=$(BOARD) -DCUSTOM_PRODUCT=$(CUSTOM_PRODUCT) -DUSE_ALGO=$(USE_ALGO) -DRAM_BASE=$(RAM_BASE) -DRAM_SIZE=$(RAM_SIZE)"

JOBS := $(shell nproc)

all:
	@echo "$(BUILDDIR)"
	@echo "input $(C_ARGS)"
	@echo "Configuring with Meson..."
#	meson setup  --cross-file riscv-none-elf.txt -Dc_args=-DBOARD=WATCHONE  out
	meson setup  --cross-file riscv-none-elf.txt -Dc_args=$(C_ARGS)  out
	@echo "Building..."
	@echo "Building with Meson and $(shell nproc) jobs..."
	meson compile -C out -j $(shell nproc)

clean:
	@echo "Cleaning build directory... "
	rm -rf out
