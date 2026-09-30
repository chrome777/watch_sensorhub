project('sensorhub', 'c',
  version: '0.1',
  default_options: ['warning_level=3', 'buildtype=debug', 'b_staticpic=false']
)

#eg: meson setup '-Dc_args=-DVERSION=shub-v1.0.1@33333 -DBOARD=WATCHONE' --cross-file riscv-none-elf.txt out
build_version = meson.get_compiler('c').get_define('VERSION')
board = meson.get_compiler('c').get_define('BOARD')
message('build VERSION: ' + build_version + ', BOARD: ' + board)

alg = meson.get_compiler('c').get_define('ALG')
message('alg='+alg)

keyval = import('keyval')
ss = import('sourceset')
#fs = import('fs')

c = meson.get_compiler('c')
combined_dependencies = []
all_inc = []

#cfi_flags=['-march=rv32gc',  '-mabi=ilp32d', '-specs=picolibc.specs', '-fshort-enums']
cfi_flags=['-march=rv32gc',  '-mabi=ilp32d', '-fno-common', '-fno-builtin', '-fno-strict-aliasing', '-fsigned-char', '-ffunction-sections', '-fdata-sections', '-fshort-enums']
cfi_flags += ['-Wno-pedantic', '-Wno-missing-braces']
cfi_flags += ['-DDEBUG_ASSERT_VERBOSE']
# Clear arrays to purge residual call stack data and ensure clean backtraces,
# especially after deep nested calls (A→A1→A2...). Critical with -ftrivial-auto-var-init=pattern.
cfi_flags += ['-ftrivial-auto-var-init=pattern']

custom_product = meson.get_compiler('c').get_define('CUSTOM_PRODUCT')
if custom_product == ''
  custom_product = 'ASRMICRO_EVB'
  message('CUSTOM_PRODUCT is undefined, use default value='+custom_product)
endif
if custom_product == 'ASRMICRO_EVB_WCN'
  config_dir_name = 'config/' + board.to_lower() + '/' + 'asrmicro_evb'
  message('CUSTOM_PRODUCT is ASRMICRO_EVB_WCN, compile same config as asrmicro_evb')
else
  config_dir_name = 'config/' + board.to_lower() + '/' + custom_product.to_lower()
endif

configure_file(
  input: 'version.c.in',
  output: 'version.c',
  configuration: { 'BUILD_VERSION': build_version, 'BOARD': board + '_' + custom_product }
)

#sasos no patch
sasos_patch_dir_name = '.'

# Enable -fstack-protect-all will make the bin a bit larger
cfi_flags += ['-fstack-protector']

###################
# board difference #
###################
# cranelb and watchone sasos headers can be different. So include sasos_dir_name/sasos.h
if board == 'CRANELB'
  cfi_flags += '-DBOARD_CRANELB=1'
  sasos_patch_dir_name = 'sasos/cranelb/patch'
  board_inc = include_directories(
    # currently craneLB use sasos same as watchone
    'boards/common/include'
  )
elif board == 'WATCHONE_Z1'
  #cfi_flags +=  '-DRUN_ON_SRAM=1'
  board_inc = include_directories(
    'boards/watchone_z1/include'
  )
elif board == 'WATCHONE'
  # Running address is different from Z1
  cfi_flags += '-DRUN_ON_XIP=1'
  board_inc = include_directories(
    'boards/common/include'
  )
elif board == 'WATCHTWO'
  cfi_flags += '-DRUN_ON_XIP=1'
  board_inc = include_directories(
    'boards/common/include'
  )
endif

config_data = configuration_data()

#convert the value of config_host from 'y' or 'n' to true or false, keyval.load from sensorhub_config
sensorhub_config_path = meson.current_source_dir() + '/' + config_dir_name + '/config.mak'
sensorhub_config = keyval.load(sensorhub_config_path)
message('sensorhub_config_path='+sensorhub_config_path)

foreach k, v: sensorhub_config
if k.startswith('CONFIG_')
  if v == 'y'
    config_data.set(k, 1)
    cfi_flags += '-D' + k
  elif v == 'n'
    config_data.set(k, 0)
  else
    config_data.set(k, v)
  endif
elif k.startswith('DEFINE_')
   cfi_flags += '-D' + k.substring(7) + '=' + v
endif
endforeach

#config.meson can update config_data
subdir('config')

#output config_build.h for check result after compile
configure_file(
  output: 'config_build.h',
  configuration: config_data
)

###################
# Target #
###################
message(cfi_flags)
add_global_arguments(cfi_flags ,language : 'c')
add_project_arguments('-Ofast', language : 'c')

#####
RAM_BASE = meson.get_compiler('c').get_define('RAM_BASE')
RAM_SIZE = meson.get_compiler('c').get_define('RAM_SIZE')

source_ld_script = meson.current_source_dir()/ 'sensorhub.lds'
target_ld_script = 'sensorhub.ld'

sensorhub_ld = custom_target('sensorhub_ld',
  command : ['riscv-none-elf-gcc', '-x', 'c', '-P', '-E', cfi_flags, source_ld_script, '-o', target_ld_script],
  input : meson.current_source_dir()/ 'sensorhub.lds',
  output: 'sensorhub.ld',
  build_by_default : true
)

link_args = [
    '-specs=picolibc.specs',
    '-nostartfiles',
    '-T', target_ld_script,
    '-Wl,-Map=' + meson.current_build_dir() +'/sensorhub.map',
    '-Wl,--sort-section=name',
    '-march=rv32gc', '-mabi=ilp32d',
]

###################
# Collect sources #
###################
component_ss = ss.source_set()
sensor_drv_ss = ss.source_set()
libsensoralg_ss = ss.source_set()
rpc_ss = ss.source_set()
hrv_ss = ss.source_set()
watchhal_ss = ss.source_set()
test_ss = ss.source_set()

# inc is same as craneg master include dir
# Meson requires relative path for include_directories()
inc = include_directories('.',
  config_dir_name,
  'include',
  'interface',
  'libsensoralg',
  'libsensoralg/include',
  'rpc/include',
  'boards/common/include',
)

config_dep = declare_dependency(
  #link_with: [],
  include_directories: [inc, board_inc],
  #dependencies: []
)

#combined_dependencies can add deps for lib
combined_dependencies += [config_dep]
#use config_dep to include config and board dir
#all_inc += [inc]
#all_inc += [board_inc]

# (Meson requires an absolute path for find_library().)
# libsasos.a
subdir('sasos')
subdir('component')

# libsensoralg_rom.a
subdir('libsensoralg')
subdir('hrv')
subdir('sensor_drv')
subdir('rpc')
subdir('watchhal')
subdir('test')

src_ss = ss.source_set()

src_ss.add(files(meson.current_build_dir() / 'version.c'))

src_ss.add(files(
  'main.c',
  'startup.c',
  'sensor.c',
  'sensorhub.c',
  'sensorhub_interface.c',
  'shub_rpc_ap.c',
  'boards/common/sensor_board_api.c',
  'boards/common/i2c_monitor.c',
  'boards/common/pin_drv.c',
  'sensorhub_i2c_config.c',
  'sensorhub_common_interface.c',
  'shell_cmd.c'
))

if board == 'CRANELB'
  src_ss.add(files(
    'sasos/cranelb/patch/periodic.c',
    'sasos/cranelb/patch/ztimer.c',
    'sasos/cranelb/patch/pm_layered.c'
  ))
endif

src_ss.add_all(when: 'CONFIG_24H_MONITOR', if_true: watchhal_ss)
src_ss.add_all(sensor_drv_ss, libsensoralg_ss, rpc_ss, hrv_ss)

src_ss = src_ss.apply(config_data, strict: false)

sensorhub_elf = executable('sensorhub.elf',
  src_ss.sources(),
  include_directories : all_inc,
  dependencies : combined_dependencies,
  link_args : link_args
)

sensorhub_bin = custom_target('sensorhub.bin',
  command : ['riscv-none-elf-objcopy', '-O', 'binary', sensorhub_elf, join_paths(meson.current_build_dir(), '@OUTPUT@')],
  input : sensorhub_elf,
  output: 'sensorhub.bin',
  build_by_default : true
)

# write size result to file out/sensorhub_elf_size_report.txt
generate_size_target = custom_target('generate_size_target',
    command: ['riscv-none-elf-size', sensorhub_elf],
    input : sensorhub_elf,
    output: 'sensorhub_elf_size_report.txt',
    depends: sensorhub_elf,
    build_by_default: true,
    capture: true
)
