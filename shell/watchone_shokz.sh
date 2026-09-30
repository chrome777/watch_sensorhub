#path
rm -rf out/build/watchone_evb_shokz
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=SHOKZ_WATCH' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_evb_shokz .
meson compile -C out/build/watchone_evb_shokz
./tools/scripts/genappcfg.sh ./out/build/watchone_evb_shokz/sensorhub.map sensorhub ./out/build/watchone_evb_shokz/sensorhub.json
