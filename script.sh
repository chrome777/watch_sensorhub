#!/bin/bash

cranew_prj="/home/zhonghuiwu/asr/cranew/cranew_d"


export PATH=/xpacks/.bin:$PATH

# rm -rf out
# # build watchone_z1
# meson setup --cross-file riscv-none-elf.txt -Dc_args="-DBOARD=WATCHONE_Z1 -DCUSTOM_PRODUCT=ASR3660" out
# meson compile -C out
# ./tools/scripts/genappcfg.sh ./out/sensorhub.map sensorhub ./out/sensorhub.json
# cp ./out/sensorhub.bin ${cranew_prj}/releasepack/images/board/watchone_z1_evb/
# cp ./out/sensorhub.json ${cranew_prj}/vendor/asrmicro/cranew_watch/sasoscfg/board/watchone_z1_evb/

# rm -rf out
# # build watchone_z1_epicaigo
# meson setup --cross-file riscv-none-elf.txt -Dc_args="-DBOARD=WATCHONE_Z1 -DCUSTOM_PRODUCT=ASR3660_EPICAIGO" out
# meson compile -C out
# ./tools/scripts/genappcfg.sh ./out/sensorhub.map sensorhub ./out/sensorhub.json
# cp ./out/sensorhub.bin ${cranew_prj}/releasepack/images/board/watchone_z1_evb_epicaigo/
# cp ./out/sensorhub.json ${cranew_prj}/vendor/asrmicro/cranew_watch/sasoscfg/board/watchone_z1_evb_epicaigo/

# rm -rf out
# # build watchone_evb
# meson setup --cross-file riscv-none-elf.txt -Dc_args="-DBOARD=WATCHONE -DCUSTOM_PRODUCT=ASR3660" out
# meson compile -C out
# ./tools/scripts/genappcfg.sh ./out/sensorhub.map sensorhub ./out/sensorhub.json
# cp ./out/sensorhub.bin ${cranew_prj}/releasepack/images/board/watchone_evb/
# cp ./out/sensorhub.json ${cranew_prj}/vendor/asrmicro/cranew_watch/sasoscfg/board/watchone_evb/

rm -rf out/build/watchone_evb_asrmicro
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=ASRMICRO_WATCH' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_evb_asrmicro .
meson compile -C out/build/watchone_evb_asrmicro
./tools/scripts/genappcfg.sh ./out/build/watchone_evb_asrmicro/sensorhub.map sensorhub ./out/build/watchone_evb_asrmicro/sensorhub.json

cranew_prj="/home/zhonghuiwu/asr/cranew/cranew_d"
cp ./out/build/watchone_evb_asrmicro/sensorhub.bin ${cranew_prj}/vendor/asrmicro/cranew_watch/sasoscfg/board/watchone_evb_asrmicro/
cp ./out/build/watchone_evb_asrmicro/sensorhub.json ${cranew_prj}/vendor/asrmicro/cranew_watch/sasoscfg/board/watchone_evb_asrmicro/
