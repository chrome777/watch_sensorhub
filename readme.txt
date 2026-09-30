#ASR watchone evb
#-------------------------------------------------------------------------------------
#config/watchone/asrmicro_evb/board_config_product.h定义不同的GPIO和I2C等硬件配置
#config/watchone/asrmicro_evb/config.mak 定义功能的编译开关。
#board_config.h  对于undef的宏定义，定义默认的宏。
#-------------------------------------------------------------------------------------
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=ASRMICRO_EVB' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_evb .
meson compile -C out/build/watchone_evb


#ASR watchone asrmicro
#-------------------------------------------------------------------------------------
#config/watchone/asrmicro_watch/board_config_product.h定义不同的GPIO和I2C等硬件配置
#config/watchone/asrmicro_watch/config.mak 定义功能的编译开关。
#board_config.h  对于undef的宏定义，定义默认的宏。
#-------------------------------------------------------------------------------------
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=ASRMICRO_WATCH' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_evb_asrmicro .
meson compile -C out/build/watchone_evb_asrmicro


#ASR watchone epicaigo
#-------------------------------------------------------------------------------------
#config/watchone/epicaigo_watch/board_config_product.h定义不同的GPIO和I2C等硬件配置
#config/watchone/epicaigo_watch/config.mak 定义功能的编译开关。
#board_config.h  对于undef的宏定义，定义默认的宏。
#-------------------------------------------------------------------------------------
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=EPICAIGO_WATCH' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_evb_epicaigo .
meson compile -C out/build/watchone_evb_epicaigo



#ASR watchone slt
#-------------------------------------------------------------------------------------
#config/watchone/asrmicro_slt/board_config_product.h定义不同的GPIO和I2C等硬件配置
#config/watchone/asrmicro_slt/config.mak 定义功能的编译开关。
#board_config.h  对于undef的宏定义，定义默认的宏。
#-------------------------------------------------------------------------------------
export PATH=/xpacks/.bin:$PATH
meson setup '-Dc_args=-DBOARD=WATCHONE -DCUSTOM_PRODUCT=ASRMICRO_SLT' -Dwarning_level=1 -Dc_std=c18 --cross-file riscv-none-elf.txt out/build/watchone_slt .
meson compile -C out/build/watchone_slt



#ASR craneLB
#-------------------------------------------------------------------------------------
#config/cranelb/board_config_product.h定义不同的GPIO和I2C等硬件配置
#config/cranelb/config.mak 定义功能的编译开关。
#board_config.h  对于undef的宏定义，定义默认的宏。
#-------------------------------------------------------------------------------------
export PATH=/xpacks/.bin:$PATH
meson setup -Dc_args="-DBOARD=CRAENLB" --cross-file riscv-none-elf.txt out
meson compile -C out
