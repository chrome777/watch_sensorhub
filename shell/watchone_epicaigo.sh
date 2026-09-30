#path
rm -rf out/build/watchone_evb_epicaigo
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=EPICAIGO_WATCH' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_evb_epicaigo .
meson compile -C out/build/watchone_evb_epicaigo
./tools/scripts/genappcfg.sh ./out/build/watchone_evb_epicaigo/sensorhub.map sensorhub ./out/build/watchone_evb_epicaigo/sensorhub.json
