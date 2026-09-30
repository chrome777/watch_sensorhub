#path
rm -rf out/build/watchone_slt
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=ASRMICRO_SLT' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_slt .
meson compile -C out/build/watchone_slt
./tools/scripts/genappcfg.sh ./out/build/watchone_slt/sensorhub.map sensorhub ./out/build/watchone_slt/sensorhub.json
