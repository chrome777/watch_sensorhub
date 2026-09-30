#path
rm -rf out
SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
export PATH=$SCRIPT_DIR/prebuilts/linux-x64/xpacks/riscv-none-elf-gcc/bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=ASRMICRO_WATCH' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out .
meson compile -C out
./tools/scripts/genappcfg.sh ./out/sensorhub.map sensorhub ./out/sensorhub.json
