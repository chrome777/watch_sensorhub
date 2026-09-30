#path
export PATH=/xpacks/.bin:$PATH
meson setup -Dc_args=-DBOARD=CRANELB --cross-file riscv-none-elf.txt out
meson compile -C out
