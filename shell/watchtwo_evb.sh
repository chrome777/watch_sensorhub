#path
rm -rf out/build/watchtwo_evb
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHTWO -DCUSTOM_PRODUCT=ASRMICRO_EVB' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchtwo_evb .
meson compile -C out/build/watchtwo_evb
./tools/scripts/genappcfg.sh ./out/build/watchtwo_evb/sensorhub.map sensorhub ./out/build/watchtwo_evb/sensorhub.json
