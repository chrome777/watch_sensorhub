c = meson.get_compiler('c')

sources = files('swimming_analysis_algo.c')
swimming_analysis_inc   = include_directories('../include')

swimming_analysis_lib = static_library('swimming_analysis',
    sources,
    include_directories: [libsensoralg_rom_inc, swimming_analysis_inc]
)

swimming_analysis_dep = declare_dependency(
    link_with: swimming_analysis_lib,
    include_directories: [libsensoralg_rom_inc, swimming_analysis_inc]
)
