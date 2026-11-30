sleep_src = files(
    'chained_chunk_buffer.c',
    'chained_chunk_buffer_sync.c',
    'sleep.c',
    'sleep_manager.c',
    'sleep_sync.c',
    'sleep_utils.c',
)

sleep_inc = include_directories(
    '.',
    '..',
)

sleep_lib = static_library(
    'sleep_lib',
    sleep_src,
    include_directories : [sleep_inc],
    dependencies : [config_dep, sasos_dep, component_dep],
)

sleep_lib_dep = declare_dependency(
    link_with : sleep_lib,
    include_directories : [sleep_inc]
)

combined_dependencies += [sleep_lib_dep]
