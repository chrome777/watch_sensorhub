platform_epicaigo_ss = files(
  'epicaigo_platform.c',
  'asr_subsampler.c',
  'sleep_os_support.c'
)

platform_epicaigo_inc = include_directories(
  '.',
  '../include',
  '../../../..',
  '../../../../include',
  '../../..',
  '../../../../component/include',
)

platform_epicaigo_lib = static_library('platform_epicaigo',
  platform_epicaigo_ss,
  include_directories: [platform_epicaigo_inc, epicaigo_inc],
  dependencies: [config_dep, sasos_dep]
)

platform_epicaigo_dep = declare_dependency(
  link_with: platform_epicaigo_lib,
  include_directories: [epicaigo_inc, platform_epicaigo_inc],
  dependencies: [config_dep, sasos_dep]
)