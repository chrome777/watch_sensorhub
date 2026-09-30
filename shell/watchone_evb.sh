#path
rm -rf out/build/watchone_evb
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=ASRMICRO_EVB' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_evb .
meson compile -C out/build/watchone_evb
./tools/scripts/genappcfg.sh ./out/build/watchone_evb/sensorhub.map sensorhub ./out/build/watchone_evb/sensorhub.json
