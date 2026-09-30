#path
rm -rf out/build/watchone_evb_sy10
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=SY10_WATCH' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_evb_sy10 .
meson compile -C out/build/watchone_evb_sy10
./tools/scripts/genappcfg.sh ./out/build/watchone_evb_sy10/sensorhub.map sensorhub ./out/build/watchone_evb_sy10/sensorhub.json
