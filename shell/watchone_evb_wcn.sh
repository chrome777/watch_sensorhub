#path
rm -rf out/build/watchone_evb_wcn
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=ASRMICRO_EVB_WCN' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_evb_wcn .
meson compile -C out/build/watchone_evb_wcn
./tools/scripts/genappcfg.sh ./out/build/watchone_evb_wcn/sensorhub.map sensorhub ./out/build/watchone_evb_wcn/sensorhub.json
