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

#cfi_flags=['-march=rv32gc', '-mabi=ilp32d', '-specs=picolibc.specs', '-fshort-enums']
cfi_flags=['-march=rv32gc', '-mabi=ilp32d', '-fno-common', '-fno-builtin', '-fno-strict-aliasing', '-fsigned-char', '-ffunction-sections', '-fdata-sections', '-fshort-enums']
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
config_dir_name = 'config/' + board.to_lower() + '/' + custom_product.to_lower()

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
#  sasos_patch_dir_name = 'sasos/cranelb/patch'
#  board_inc = include_directories(
#    # currently craneLB use sasos same as watchone
#    'boards/common/include'
#  )
elif board == 'WATCHONE_Z1'
  #cfi_flags +=  '-DRUN_ON_SRAM=1'
#  board_inc = include_directories(
#    'boards/watchone_z1/include'
#  )
elif board == 'WATCHONE'
  # Running address is different from Z1
  cfi_flags += '-DRUN_ON_XIP=1'
#  board_inc = include_directories(
#    'boards/common/include'
#  )
elif board == 'WATCHTWO'
  cfi_flags += '-DRUN_ON_XIP=1'
#  board_inc = include_directories(
#    'boards/common/include'
#  )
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

source_ld_script = meson.current_source_dir() / 'sensorhub.lds'
target_ld_script = 'sensorhub.ld'

sensorhub_ld = custom_target('sensorhub_ld',
  command : ['riscv-none-elf-gcc', '-x', 'c', '-P', '-E', cfi_flags, source_ld_script, '-o', target_ld_script],
  input : source_ld_script,
  output: target_ld_script,
  build_by_default : true
)

link_args = [
    '-specs=picolibc.specs',
    '-nostartfiles',
    '-T', target_ld_script,
    '-Wl,-Map=' + meson.current_build_dir() +'/sensorhub.map',
    '-Wl,--sort-section=name',
    '-march=rv32gc', '-mabi=ilp32d',
    '-Wl,--gc-sections',
]

###################
# Collect sources #
###################

# inc is same as craneg master include dir
# Meson requires relative path for include_directories()
inc = include_directories(
  '.',
  'sdk/include',
  'sdk/include/boards/common/include',
  'sdk/include/component/include',
  'sdk/include/interface',
  'sdk/include/libsensoralg',
  'sdk/include/rpc/include',
  'sdk/include/sasos',
  'sdk/include/sasos/sasos',
  'sdk/include/sensor_drv/3in1_sensor',
  'sdk/include/sensor_drv/als_sensor',
  'sdk/include/sensor_drv/barometric_sensor',
  'sdk/include/sensor_drv/gsensor',
  'sdk/include/sensor_drv/hr_sensor',
  'sdk/include/sensor_drv/msensor',
  'sdk/include/sensor_drv/psensor',
  'sdk/include/sensor_drv/temperature_sensor',
  'sdk/include/sensor_drv/uvsensor',
  'sdk/include/sensor_drv/vadsensor',
  config_dir_name
)

config_dep = declare_dependency(
  #link_with: [],
  include_directories: [inc],
  #dependencies: []
)

#combined_dependencies can add deps for lib
combined_dependencies += [config_dep]
#use config_dep to include config and board dir
#all_inc += [inc]
#all_inc += [board_inc]

src_ss = ss.source_set()

src_ss.add(files(meson.current_build_dir() / 'version.c'))

# (Meson requires an absolute path for find_library().)
subdir('custom')

src_ss = src_ss.apply(config_data, strict: false)

find_prog = find_program('find', required: false)
if find_prog.found()
  obj_files_cmd = run_command('find', meson.current_source_dir() / 'sdk/objs', '-name', '*.o', check: true)
  obj_files = obj_files_cmd.stdout().strip().split('\n')

  # Discover all *.a in sdk/libs and add them via find_library so they
  # land inside Meson's --start-group/--end-group together with the
  # custom algo deps. This lets the linker resolve mutual references
  # between sdk objs, sdk prebuilt libs, and custom algo libs.
  lib_files_cmd = run_command('find', meson.current_source_dir() / 'sdk/libs',
                              '-maxdepth', '1', '-name', '*.a', check: true)
  sdk_lib_paths = lib_files_cmd.stdout().strip().split('\n')
  sdk_lib_dir   = meson.current_source_dir() / 'sdk/libs'

  foreach p : sdk_lib_paths
    if p != ''
      # basename: /abs/path/libfoo_bar.a -> libfoo_bar.a
      basename = p.split('/')[-1]
      # strip 'lib' prefix and '.a' suffix -> foo_bar
      libname  = basename.substring(3).replace('.a', '')
      combined_dependencies += c.find_library(libname, dirs: sdk_lib_dir)
    endif
  endforeach
else
  obj_files = []
endif

sensorhub_elf = executable('sensorhub.elf',
  src_ss.sources(),
  objects: obj_files,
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
