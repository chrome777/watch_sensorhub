#path
rm -rf out/build/watchone_evb_asrmicro
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=ASRMICRO_WATCH' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_evb_asrmicro .
meson compile -C out/build/watchone_evb_asrmicro
./tools/scripts/genappcfg.sh ./out/build/watchone_evb_asrmicro/sensorhub.map sensorhub ./out/build/watchone_evb_asrmicro/sensorhub.json
