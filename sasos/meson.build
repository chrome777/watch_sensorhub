#watchOne and watchTwo same sasos.bin which uses chipid.
sasos_dir_name = 'watchone'

sasos_inc = include_directories('.',
  sasos_patch_dir_name,
  sasos_dir_name,
  )

# (Meson requires an absolute path for find_library().)
# libsasos.a
libsasos = meson.get_compiler('c').find_library('sasos',
                          dirs : meson.current_source_dir() / sasos_dir_name)

sasos_dep = declare_dependency(
  #link_with: [],
  include_directories: [sasos_inc],
  dependencies: [libsasos]
)

combined_dependencies += [sasos_dep]
